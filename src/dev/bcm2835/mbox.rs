//! The BCM2835 ARM ↔ VideoCore mailbox, and a behavioural model of the
//! VideoCore firmware that answers it.
//!
//! On the silicon the ARM is the junior partner: the VideoCore boots first,
//! owns the clocks, the power domains and the display, and the ARM asks it for
//! all of them through two 8-deep FIFOs of 32-bit words. The firmware on the
//! other end is closed, so it is modelled **by what it answers**, as the
//! Raspberry Pi firmware wiki documents those answers — not by running it.
//!
//! # The register block (bus `0x7E00B880`, ARM physical `0x2000B880`)
//!
//! ```text
//!   mailbox 0 (VC → ARM)          mailbox 1 (ARM → VC)
//!   0x00  read (pops)             0x20  write (pushes)
//!   0x10  peek                    0x30  peek
//!   0x14  sender                  0x34  sender
//!   0x18  status                  0x38  status
//!   0x1c  config                  0x3c  config
//! ```
//!
//! Status bit 31 is FULL and bit 30 EMPTY. Only mailbox 0 interrupts the ARM,
//! so the ARM reads mailbox 0 and writes mailbox 1, and the wiki says it should
//! never do the reverse; here a write to mailbox 0 is ignored and a read of
//! mailbox 1's data word reads zero.
//!
//! Mailbox 0's config register is stored, and its **bit 0 is taken to enable
//! the "data available" interrupt** — the wiki names the register but not its
//! bits, so this is the model's one assumption about the interrupt. `irq`
//! (the ARM basic interrupt 1, Peripherals §7.5) is high while mailbox 0 holds
//! a word and that bit is set.
//!
//! # Time, and the VideoCore's latency
//!
//! A write to mailbox 1 is answered **inside the write**: the property buffer
//! is read, processed and written back, and the reply is in mailbox 0 before
//! the store instruction retires. The real firmware takes microseconds, and
//! nothing a guest can correctly depend on reads the gap — every documented
//! client polls EMPTY or waits for the interrupt. Synchronous is deterministic
//! and costs no scheduler event.
//!
//! Mailbox 0 is eight words deep. Mailbox 1 reports FULL while mailbox 0 is
//! full — the VideoCore cannot answer, so it is not taking requests — and a
//! request written regardless is dropped unanswered.
//!
//! # Channels
//!
//! * **8, property tags (ARM → VC)** — [the property interface](#the-property-interface).
//! * **1, the legacy framebuffer** — a ten-word structure, answered with data
//!   0 for success and 1 for failure. The wiki marks it deprecated; it is here
//!   because bare-metal programs still use it.
//! * Every other channel is unanswered: a power-management, LED, VCHIQ or
//!   touch-screen request gets no reply, which is what a firmware without
//!   that service does. (VCHIQ itself is set up through a property tag, the
//!   hand-off below, not through its channel.)
//!
//! The data word is an address whose top two bits select a VideoCore cache
//! alias (`accessing-mailboxes`): it is cleared to get the ARM physical
//! address of the buffer. That is right for both of the forms the wiki
//! mentions — a physical address and a `0x40000000`/`0xC0000000` bus address.
//!
//! # The property interface
//!
//! A buffer of `size`, `code`, then tags of `id`, value buffer size,
//! request/response word and value; a zero id ends it. Each tag the model
//! knows gets its value written (truncated to the value buffer) and its
//! response word set to `0x80000000 | length`, where `length` is the length the
//! answer *wanted*; the buffer code becomes `0x80000000`, or `0x80000001` if
//! the buffer was malformed (a tag running off its end). **An unknown tag is
//! left untouched**, response bit clear, as the wiki says.
//!
//! | Group | Tags answered |
//! | --- | --- |
//! | VideoCore | firmware revision |
//! | Hardware | board model, revision, MAC, serial, ARM memory, VC memory, clocks |
//! | Config | command line |
//! | Resources | DMA channels |
//! | Power | get state, get timing (always 0 µs), set state (the wait bit costs nothing) |
//! | Clocks | get/set state, get/set rate, measured rate, max, min, turbo |
//! | Voltage | get/set (fixed typical values), max, min; temperature and max temperature |
//! | GPU memory | allocate → handle 0 (no allocator: failure); lock → 0; unlock/release → 1 (failure); Dispmanx handle → failure |
//! | Display | EDID → status 1 (no display attached); cursor info/state → accepted |
//! | LEDs | get/test/set onboard LED status |
//! | Framebuffer | every tag of the wiki's list, with its all-in-one-operation rules |
//! | VCHIQ | the hand-off `0x00048010`: the slot memory's bus address, passed to the linked `bcm2835.vchiq`, answered with its status |
//!
//! *Execute code* is deliberately unanswered: there is no VideoCore to run it
//! on, and a fabricated `r0` would be a lie the caller cannot detect.
//!
//! Clocks 1–10 (EMMC, UART, ARM, CORE, V3D, H264, ISP, SDRAM, PIXEL, PWM)
//! exist, as the IDs a BCM2835 has; 11 upwards are later SoCs' and report "does
//! not exist". The ARM clock may be set between 700 MHz and the board's
//! `arm-hz`; the others are fixed at their rate, which "may be clamped to the
//! supported range" permits. Power device IDs 0–8 exist and start off.
//!
//! # The framebuffer
//!
//! The wiki's rules: all framebuffer tags of one request are one operation;
//! Test tags may not be mixed with Get/Set tags (if they are, no framebuffer
//! tag is answered); Gets are answered after all Sets; and without an
//! *allocate* tag a Set takes effect only if it fits the current buffer
//! without changing its base or size — otherwise the previous values stand.
//! An unsupported value (a dimension of zero or over 4096, a depth other than
//! 8, 16, 24 or 32) answers with the previous one.
//!
//! The buffer is carved from the VideoCore's share of SDRAM — the top
//! `gpu-mem` bytes — aligned to the requested alignment (a power of two; zero
//! means 16 bytes). The pitch is the row's bytes rounded up to 16. Over the
//! property channel the base is returned as the wiki says, an ARM physical
//! address — OR'd with `fb-alias`, zero by default, for a guest that expects
//! a bus address there; over channel 1 it is OR'd with `bus-alias`
//! (`0x40000000`, the L2-cached alias the wiki's example shows).
//!
//! Pixels are read for the host straight out of guest memory, with debug
//! attributes so that looking perturbs nothing: 8 bits through the 256-entry
//! palette (each entry `0xAABBGGRR`), 16 bits as RGB565, 24 and 32 bits as
//! byte triples. The pixel order tag decides which end red is at — order 1
//! (RGB) puts red in the low byte (or the top five bits of a 565 pixel), order
//! 0 (BGR) blue. The visible window is the physical size, at the virtual
//! offset; a blanked screen is black.
//!
//! # Frames
//!
//! There is no vertical sync to model, but a host has to know when to look
//! again. The device is lazily advanced on a clock domain whose **one tick is
//! one frame** — a machine file binds `clock = ` a 60 Hz oscillator — and
//! the frame counter is that tick. It asks to be woken once a frame only while
//! a framebuffer is allocated, so a board with no display pays nothing.
//!
//! # Sources
//!
//! The Raspberry Pi firmware wiki's *Mailboxes*, *Accessing mailboxes*,
//! *Mailbox property interface* and *Mailbox framebuffer interface* pages, and
//! Broadcom's *BCM2835 ARM Peripherals* §1.2 (the bus and physical address
//! maps) and §7.5 (the mailbox's ARM interrupt). The wiki documents the
//! interface, not the firmware; no firmware, Linux driver, boot loader or
//! emulator source of any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::String;
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireSource};
use crate::machine::realize::{BindCtx, Instance};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.mbox";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x40;

/// The mailbox interrupt, ARM basic IRQ 1.
pub const IRQ_PIN: &str = "irq";

/// How many words each mailbox holds.
pub const FIFO_DEPTH: usize = 8;

/// Status bit 31: the mailbox is full.
pub const STATUS_FULL: u32 = 1 << 31;
/// Status bit 30: the mailbox is empty.
pub const STATUS_EMPTY: u32 = 1 << 30;

/// The property channel, ARM to VideoCore.
pub const CHANNEL_PROPERTY: u32 = 8;
/// The legacy framebuffer channel.
pub const CHANNEL_FRAMEBUFFER: u32 = 1;

/// A property buffer's "request successful" code.
pub const RESPONSE_OK: u32 = 0x8000_0000;
/// A property buffer's "error parsing request buffer" code.
pub const RESPONSE_ERROR: u32 = 0x8000_0001;

/// The largest property buffer processed. A palette tag is about a kilobyte;
/// anything near this is a guest bug, and the cap bounds the work one store can
/// cause.
const MAX_BUFFER: u32 = 64 * 1024;

/// The largest framebuffer dimension accepted.
const MAX_DIM: u32 = 4096;

/// How many clock IDs the model keeps state for (0 is reserved).
const CLOCKS: usize = 16;
/// The highest clock ID a BCM2835 has: PWM.
const LAST_CLOCK: u32 = 10;
/// The highest power device ID modelled: CCP2TX.
const LAST_POWER_DEVICE: u32 = 8;
/// The ARM clock's ID.
const CLOCK_ARM: u32 = 3;
/// The slowest the ARM clock may be set to.
const ARM_MIN_HZ: u32 = 700_000_000;

/// No pending event.
const NEVER: u64 = u64::MAX;

const MB0_READ: u64 = 0x00;
const MB0_PEEK: u64 = 0x10;
const MB0_SENDER: u64 = 0x14;
const MB0_STATUS: u64 = 0x18;
const MB0_CONFIG: u64 = 0x1c;
const MB1_WRITE: u64 = 0x20;
const MB1_STATUS: u64 = 0x38;
const MB1_CONFIG: u64 = 0x3c;

/// Mailbox 0 config bit 0: interrupt when data is available (see the module
/// docs for why this bit).
const CONFIG_IRQ_DATA: u32 = 1;

/// What the board says about itself: fixed at construction.
#[derive(Debug, Clone)]
struct Board {
    ram_size: u32,
    gpu_mem: u32,
    revision: u32,
    model: u32,
    serial: u64,
    mac: [u8; 6],
    firmware_revision: u32,
    cmdline: String,
    dma_mask: u32,
    default_rates: [u32; CLOCKS],
    arm_max: u32,
    fb_alias: u32,
    bus_alias: u32,
    default_width: u32,
    default_height: u32,
    default_depth: u32,
}

impl Board {
    /// Where the VideoCore's share of SDRAM starts.
    fn vc_base(&self) -> u32 {
        self.ram_size - self.gpu_mem
    }

    fn clock_range(&self, id: u32) -> (u32, u32) {
        if id == CLOCK_ARM {
            (ARM_MIN_HZ.min(self.arm_max), self.arm_max)
        } else {
            let rate = self.default_rates.get(id as usize).copied().unwrap_or(0);
            (rate, rate)
        }
    }
}

/// The framebuffer as the property interface describes it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Fb {
    phys_w: u32,
    phys_h: u32,
    virt_w: u32,
    virt_h: u32,
    depth: u32,
    /// 0 BGR, 1 RGB.
    order: u32,
    alpha: u32,
    xoff: u32,
    yoff: u32,
    overscan: [u32; 4],
    /// ARM physical; meaningful while `size != 0`.
    base: u32,
    size: u32,
    /// Bit 0 of the blank tag: 1 is blanked.
    blank: u32,
    palette: [u32; 256],
}

impl Fb {
    fn reset(board: &Board) -> Fb {
        Fb {
            phys_w: board.default_width,
            phys_h: board.default_height,
            virt_w: board.default_width,
            virt_h: board.default_height,
            depth: board.default_depth,
            order: 0,
            alpha: 0,
            xoff: 0,
            yoff: 0,
            overscan: [0; 4],
            base: 0,
            size: 0,
            blank: 0,
            palette: [0; 256],
        }
    }

    fn allocated(&self) -> bool {
        self.size != 0
    }

    fn pitch(&self) -> u32 {
        pitch_for(self.virt_w, self.depth)
    }

    fn needed(&self) -> u64 {
        u64::from(self.pitch()) * u64::from(self.virt_h)
    }

    /// Carve the buffer out of the VideoCore's share. False, and no change,
    /// if the alignment is unsupported or the buffer does not fit.
    fn allocate(&mut self, board: &Board, align: u32) -> bool {
        let align = if align == 0 { 16 } else { align };
        if !align.is_power_of_two() || align > board.gpu_mem.max(16) {
            return false;
        }
        let base = u64::from(board.vc_base()).next_multiple_of(u64::from(align.max(16)));
        let size = self.needed();
        if size == 0 || base + size > u64::from(board.ram_size) {
            return false;
        }
        self.base = base as u32;
        self.size = size as u32;
        true
    }
}

/// The row length in bytes, rounded up to 16.
fn pitch_for(width: u32, depth: u32) -> u32 {
    let bytes = u64::from(width) * u64::from(depth).div_ceil(8);
    (bytes.next_multiple_of(16)).min(u64::from(u32::MAX)) as u32
}

fn valid_dim(w: u32, h: u32) -> bool {
    (1..=MAX_DIM).contains(&w) && (1..=MAX_DIM).contains(&h)
}

fn valid_depth(depth: u32) -> bool {
    matches!(depth, 8 | 16 | 24 | 32)
}

/// Everything a snapshot carries.
#[derive(Debug, Clone)]
struct State {
    fifo: VecDeque<u32>,
    config0: u32,
    config1: u32,
    fb: Fb,
    rates: [u32; CLOCKS],
    /// One bit per clock ID: running.
    clocks_on: u32,
    /// One bit per power device ID: on.
    power_on: u32,
    /// The status LED (pin 42) and power LED (pin 130).
    leds: [u32; 2],
    turbo: u32,
}

impl State {
    fn reset(board: &Board) -> State {
        // Every clock that exists comes up running at its default rate: the
        // firmware brought the board up before the ARM saw it.
        let mut clocks_on = 0;
        for id in 1..=LAST_CLOCK {
            clocks_on |= 1 << id;
        }
        State {
            fifo: VecDeque::with_capacity(FIFO_DEPTH),
            config0: 0,
            config1: 0,
            fb: Fb::reset(board),
            rates: board.default_rates,
            clocks_on,
            power_on: 0,
            leds: [0, 1],
            turbo: 0,
        }
    }

    fn irq(&self) -> bool {
        !self.fifo.is_empty() && self.config0 & CONFIG_IRQ_DATA != 0
    }
}

// ---------------------------------------------------------------------------
// The property interface
// ---------------------------------------------------------------------------

fn rd(buf: &[u8], at: usize) -> u32 {
    buf.get(at..at + 4)
        .map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

fn wr(buf: &mut [u8], at: usize, value: u32) {
    if let Some(b) = buf.get_mut(at..at + 4) {
        b.copy_from_slice(&value.to_le_bytes());
    }
}

/// One tag's position in the buffer.
#[derive(Debug, Clone, Copy)]
struct Tag {
    /// The tag's first byte.
    at: usize,
    id: u32,
    /// The value buffer's size in bytes.
    len: usize,
}

impl Tag {
    /// Request word `i` of the value buffer, zero past its end.
    fn arg(&self, buf: &[u8], i: usize) -> u32 {
        if (i + 1) * 4 > self.len {
            return 0;
        }
        rd(buf, self.at + 12 + i * 4)
    }

    /// Write `data` as the response, truncated to the value buffer, and mark
    /// the tag answered with the length it wanted.
    fn respond(&self, buf: &mut [u8], data: &[u8]) {
        let n = data.len().min(self.len);
        let start = self.at + 12;
        if let Some(dst) = buf.get_mut(start..start + n) {
            dst.copy_from_slice(&data[..n]);
        }
        wr(
            buf,
            self.at + 8,
            RESPONSE_OK | (data.len() as u32 & 0x7fff_ffff),
        );
    }

    fn respond_words(&self, buf: &mut [u8], words: &[u32]) {
        let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        self.respond(buf, &bytes);
    }

    /// Which framebuffer operation this is, if it is one: 0 get, 4 test, 8 set.
    fn fb_kind(&self) -> Option<u32> {
        (self.id >> 16 == 4).then_some((self.id >> 12) & 0xf)
    }

    /// The operation with the get/test/set nibble cleared.
    fn fb_op(&self) -> u32 {
        self.id & !0xf000
    }
}

/// Walk the buffer's tags. `None` if one runs past the end.
fn tags(buf: &[u8]) -> (Vec<Tag>, bool) {
    let mut out = Vec::new();
    let mut at = 8usize;
    loop {
        if at + 4 > buf.len() {
            return (out, false);
        }
        let id = rd(buf, at);
        if id == 0 {
            return (out, true);
        }
        if at + 12 > buf.len() {
            return (out, false);
        }
        let len = rd(buf, at + 4) as usize;
        if len > buf.len() || at + 12 + len > buf.len() {
            return (out, false);
        }
        out.push(Tag { at, id, len });
        at += 12 + len.next_multiple_of(4);
    }
}

/// The VCHIQ hand-off: one word, the bus address of the slot memory the
/// ARM has laid out; the answer is zero when the VideoCore took it. Not in
/// the firmware wiki's tag list; learnt from what the Linux kernel on the
/// SeedSigner OS image sends and accepts, black-box (`bcm2835::vchiq`).
pub const VCHIQ_INIT: u32 = 0x0004_8010;

const FB_ALLOCATE: u32 = 0x0004_0001;
/// Release buffer: a Set-numbered tag whose nibble-cleared form is
/// [`FB_ALLOCATE`]'s, so it is matched by its full id.
const FB_RELEASE: u32 = 0x0004_8001;
const FB_BLANK: u32 = 0x0004_0002;
const FB_PHYS: u32 = 0x0004_0003;
const FB_VIRT: u32 = 0x0004_0004;
const FB_DEPTH: u32 = 0x0004_0005;
const FB_ORDER: u32 = 0x0004_0006;
const FB_ALPHA: u32 = 0x0004_0007;
const FB_PITCH: u32 = 0x0004_0008;
const FB_OFFSET: u32 = 0x0004_0009;
const FB_OVERSCAN: u32 = 0x0004_000a;
const FB_PALETTE: u32 = 0x0004_000b;

/// Apply one framebuffer Set or Test tag to `fb`. Returns false for a palette
/// request that is invalid (which is answered, not ignored).
fn fb_apply(fb: &mut Fb, tag: &Tag, buf: &[u8]) -> bool {
    let a = |i| tag.arg(buf, i);
    match tag.fb_op() {
        FB_BLANK => fb.blank = a(0) & 1,
        FB_PHYS => {
            if valid_dim(a(0), a(1)) {
                (fb.phys_w, fb.phys_h) = (a(0), a(1));
            }
        }
        FB_VIRT => {
            if valid_dim(a(0), a(1)) {
                (fb.virt_w, fb.virt_h) = (a(0), a(1));
            }
        }
        FB_DEPTH => {
            if valid_depth(a(0)) {
                fb.depth = a(0);
            }
        }
        FB_ORDER => {
            if a(0) <= 1 {
                fb.order = a(0);
            }
        }
        FB_ALPHA => {
            if a(0) <= 2 {
                fb.alpha = a(0);
            }
        }
        FB_OFFSET => (fb.xoff, fb.yoff) = (a(0), a(1)),
        FB_OVERSCAN => fb.overscan = [a(0), a(1), a(2), a(3)],
        FB_PALETTE => {
            let (first, count) = (a(0) as usize, a(1) as usize);
            if first > 255 || count == 0 || first + count > 256 || 8 + count * 4 > tag.len {
                return false;
            }
            for i in 0..count {
                fb.palette[first + i] = a(2 + i);
            }
        }
        _ => {}
    }
    true
}

/// The answer to a framebuffer Get (or a Set/Test, which answer with the same
/// shape) from `fb`.
fn fb_answer(fb: &Fb, op: u32, palette_ok: bool) -> Option<Vec<u32>> {
    Some(match op {
        FB_BLANK => vec![fb.blank],
        FB_PHYS => vec![fb.phys_w, fb.phys_h],
        FB_VIRT => vec![fb.virt_w, fb.virt_h],
        FB_DEPTH => vec![fb.depth],
        FB_ORDER => vec![fb.order],
        FB_ALPHA => vec![fb.alpha],
        FB_PITCH => vec![fb.pitch()],
        FB_OFFSET => vec![fb.xoff, fb.yoff],
        FB_OVERSCAN => fb.overscan.to_vec(),
        FB_PALETTE => vec![u32::from(!palette_ok)],
        _ => return None,
    })
}

impl Board {
    /// Answer one property buffer in place.
    fn property(&self, s: &mut State, buf: &mut [u8]) {
        let (list, well_formed) = tags(buf);
        // The VCHIQ hand-off sits in the framebuffer's tag group by number
        // and is not a framebuffer tag; `Shared::property` answered it.
        let list: Vec<Tag> = list.into_iter().filter(|t| t.id != VCHIQ_INIT).collect();
        let fb_tags: Vec<&Tag> = list.iter().filter(|t| t.fb_kind().is_some()).collect();
        let has_test = fb_tags.iter().any(|t| t.fb_kind() == Some(4));
        let has_get_set = fb_tags.iter().any(|t| t.fb_kind() != Some(4));
        let fb_answered = !(has_test && has_get_set);

        // Everything that is not the framebuffer, in order.
        for tag in list.iter().filter(|t| t.fb_kind().is_none()) {
            self.answer(s, tag, buf);
        }

        if fb_answered && !fb_tags.is_empty() {
            self.framebuffer(s, &fb_tags, buf);
        }
        wr(
            buf,
            4,
            if well_formed {
                RESPONSE_OK
            } else {
                RESPONSE_ERROR
            },
        );
    }

    /// The framebuffer tags of one request, as one operation.
    fn framebuffer(&self, s: &mut State, tags: &[&Tag], buf: &mut [u8]) {
        // Tests: each against the current state, answering what would result,
        // changing nothing.
        for tag in tags.iter().filter(|t| t.fb_kind() == Some(4)) {
            let mut trial = s.fb;
            let ok = fb_apply(&mut trial, tag, buf);
            if let Some(words) = fb_answer(&trial, tag.fb_op(), ok) {
                tag.respond_words(buf, &words);
            }
        }
        // Sets, onto a copy.
        let mut next = s.fb;
        let mut palette_ok = true;
        for tag in tags.iter().filter(|t| t.fb_kind() == Some(8)) {
            if tag.id == FB_RELEASE {
                continue; // release, below
            }
            palette_ok &= fb_apply(&mut next, tag, buf);
        }
        // Blank is a Get-numbered tag that changes state (0x00040002).
        for tag in tags.iter().filter(|t| t.id == FB_BLANK) {
            next.blank = tag.arg(buf, 0) & 1;
        }
        let release = tags.iter().any(|t| t.id == FB_RELEASE);
        let allocate = tags.iter().find(|t| t.id == FB_ALLOCATE);
        if let Some(tag) = allocate {
            let align = tag.arg(buf, 0);
            if next.allocate(self, align) {
                s.fb = next;
            } else {
                // An unsupported request leaves everything as it was.
                next.base = s.fb.base;
                next.size = s.fb.size;
                if !s.fb.allocated() || next.needed() <= u64::from(s.fb.size) {
                    s.fb = next;
                }
            }
        } else if !s.fb.allocated() || next.needed() <= u64::from(s.fb.size) {
            // It fits the buffer there is (or there is none to change).
            s.fb = next;
        }
        if release {
            s.fb.base = 0;
            s.fb.size = 0;
        }
        // Gets and Sets answer from the result.
        for tag in tags.iter().filter(|t| t.fb_kind() != Some(4)) {
            match tag.id {
                FB_ALLOCATE => {
                    let base = if s.fb.allocated() {
                        s.fb.base | self.fb_alias
                    } else {
                        0
                    };
                    tag.respond_words(buf, &[base, s.fb.size]);
                }
                FB_RELEASE => tag.respond(buf, &[]),
                _ => {
                    if let Some(words) = fb_answer(&s.fb, tag.fb_op(), palette_ok) {
                        if tag.fb_op() == FB_PALETTE && tag.fb_kind() == Some(0) {
                            tag.respond_words(buf, &s.fb.palette);
                        } else {
                            tag.respond_words(buf, &words);
                        }
                    }
                }
            }
        }
    }

    /// One non-framebuffer tag.
    fn answer(&self, s: &mut State, tag: &Tag, buf: &mut [u8]) {
        let a = |i| tag.arg(buf, i);
        let words: Vec<u32> = match tag.id {
            0x0000_0001 => vec![self.firmware_revision],
            0x0001_0001 => vec![self.model],
            0x0001_0002 => vec![self.revision],
            0x0001_0003 => {
                tag.respond(buf, &self.mac);
                return;
            }
            0x0001_0004 => vec![self.serial as u32, (self.serial >> 32) as u32],
            0x0001_0005 => vec![0, self.vc_base()],
            0x0001_0006 => vec![self.vc_base(), self.gpu_mem],
            0x0001_0007 => (1..=LAST_CLOCK).flat_map(|id| [0, id]).collect(),
            0x0005_0001 => {
                let line = self.cmdline.clone();
                tag.respond(buf, line.as_bytes());
                return;
            }
            0x0006_0001 => vec![self.dma_mask],
            // Power.
            0x0002_0001 => {
                let id = a(0);
                vec![id, power_state(s.power_on, id)]
            }
            0x0002_0002 => vec![a(0), 0],
            0x0002_8001 => {
                let id = a(0);
                if id <= LAST_POWER_DEVICE {
                    if a(1) & 1 != 0 {
                        s.power_on |= 1 << id;
                    } else {
                        s.power_on &= !(1 << id);
                    }
                }
                vec![id, power_state(s.power_on, id)]
            }
            // Clocks.
            0x0003_0001 => {
                let id = a(0);
                vec![id, clock_state(s.clocks_on, id)]
            }
            0x0003_8001 => {
                let id = a(0);
                if (1..=LAST_CLOCK).contains(&id) {
                    if a(1) & 1 != 0 {
                        s.clocks_on |= 1 << id;
                    } else {
                        s.clocks_on &= !(1 << id);
                    }
                }
                vec![id, clock_state(s.clocks_on, id)]
            }
            0x0003_0002 | 0x0003_0047 => {
                let id = a(0);
                vec![id, clock_rate(&s.rates, id)]
            }
            0x0003_8002 => {
                let id = a(0);
                if (1..=LAST_CLOCK).contains(&id) {
                    let (min, max) = self.clock_range(id);
                    s.rates[id as usize] = a(1).clamp(min, max);
                }
                vec![id, clock_rate(&s.rates, id)]
            }
            0x0003_0004 | 0x0003_0007 => {
                let id = a(0);
                let rate = if (1..=LAST_CLOCK).contains(&id) {
                    let (min, max) = self.clock_range(id);
                    if tag.id == 0x0003_0004 { max } else { min }
                } else {
                    0
                };
                vec![id, rate]
            }
            0x0003_0009 => vec![a(0), s.turbo],
            0x0003_8009 => {
                s.turbo = a(1) & 1;
                vec![a(0), s.turbo]
            }
            // Voltage: the typical 1.2 V everywhere, and nothing changes it.
            0x0003_0003 | 0x0003_8003 | 0x0003_0005 | 0x0003_0008 => {
                let id = a(0);
                let uv = if (1..=4).contains(&id) {
                    1_200_000
                } else {
                    0x8000_0000
                };
                vec![id, uv]
            }
            // Temperature: a SoC at a comfortable 45 °C, rated to 85.
            0x0003_0006 => vec![a(0), 45_000],
            0x0003_000a => vec![a(0), 85_000],
            // GPU memory: there is no VideoCore allocator behind this model.
            0x0003_000c | 0x0003_000d => vec![0],
            0x0003_000e | 0x0003_000f => vec![1],
            0x0003_0014 => vec![1, 0],
            0x0003_0020 => {
                let mut v = vec![0u32; 2 + 32];
                v[0] = a(0);
                v[1] = 1;
                v
            }
            // LEDs: 42 is the status LED, 130 the power LED.
            0x0003_0041 | 0x0003_4041 => vec![42, s.leds[0]],
            0x0003_8041 => {
                let (pin, on) = (a(0), a(1) & 1);
                match pin {
                    42 => s.leds[0] = on,
                    130 => s.leds[1] = on,
                    _ => {}
                }
                vec![pin, on]
            }
            // The hardware cursor: accepted, and nothing draws it.
            0x0000_8010 | 0x0000_8011 => vec![0],
            _ => return,
        };
        tag.respond_words(buf, &words);
    }

    /// The legacy channel-1 framebuffer structure, in place. True on success.
    fn legacy(&self, s: &mut State, buf: &mut [u8]) -> bool {
        let w = |i: usize| rd(buf, i * 4);
        let mut fb = s.fb;
        if !valid_dim(w(0), w(1)) || !valid_dim(w(2), w(3)) || !valid_depth(w(5)) {
            wr(buf, 32, 0);
            wr(buf, 36, 0);
            return false;
        }
        (fb.phys_w, fb.phys_h, fb.virt_w, fb.virt_h) = (w(0), w(1), w(2), w(3));
        fb.depth = w(5);
        (fb.xoff, fb.yoff) = (w(6), w(7));
        if !fb.allocate(self, 16) {
            wr(buf, 32, 0);
            wr(buf, 36, 0);
            return false;
        }
        s.fb = fb;
        wr(buf, 16, fb.pitch());
        wr(buf, 32, fb.base | self.bus_alias);
        wr(buf, 36, fb.size);
        true
    }
}

fn power_state(on: u32, id: u32) -> u32 {
    if id > LAST_POWER_DEVICE {
        return 2;
    }
    (on >> id) & 1
}

fn clock_state(on: u32, id: u32) -> u32 {
    if !(1..=LAST_CLOCK).contains(&id) {
        return 2;
    }
    (on >> id) & 1
}

fn clock_rate(rates: &[u32; CLOCKS], id: u32) -> u32 {
    if (1..=LAST_CLOCK).contains(&id) {
        rates[id as usize]
    } else {
        0
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

struct Shared {
    board: Board,
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    bus: Mutex<Option<Weak<AddressSpace>>>,
    requester: Mutex<RequesterId>,
    /// The VideoCore's VCHIQ end, when the machine links one (`vchiq`).
    vchiq: Mutex<Option<Arc<super::vchiq::VideoCore>>>,
    /// Frames: the tick of the device's one-per-frame clock.
    tick: AtomicU64,
    next_event: AtomicU64,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("revision", &self.board.revision)
            .field("tick", &self.tick.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl Shared {
    fn drive(&self) {
        let level = self.state.lock().irq();
        let out = self.irq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(level));
        }
    }

    fn publish(&self, s: &State) {
        let now = self.tick.load(Ordering::Relaxed);
        let next = if s.fb.allocated() {
            now.saturating_add(1)
        } else {
            NEVER
        };
        self.next_event.store(next, Ordering::Relaxed);
    }

    fn space(&self) -> Option<Arc<AddressSpace>> {
        self.bus.lock().as_ref().and_then(Weak::upgrade)
    }

    fn attrs(&self) -> MemAttrs {
        MemAttrs {
            requester: *self.requester.lock(),
            ..MemAttrs::DEFAULT
        }
    }

    /// A request written to mailbox 1.
    fn request(&self, value: u32) {
        if self.state.lock().fifo.len() >= FIFO_DEPTH {
            // The VideoCore cannot answer, so the request is lost; mailbox 1
            // said FULL.
            return;
        }
        let channel = value & 0xf;
        let addr = u64::from(value & 0x3fff_fff0);
        let reply = match channel {
            CHANNEL_PROPERTY => self.property(addr).then_some(value),
            CHANNEL_FRAMEBUFFER => self.legacy(addr).map(|ok| {
                if ok {
                    CHANNEL_FRAMEBUFFER
                } else {
                    0x10 | CHANNEL_FRAMEBUFFER
                }
            }),
            _ => None,
        };
        if let Some(reply) = reply {
            let mut s = self.state.lock();
            if s.fifo.len() < FIFO_DEPTH {
                s.fifo.push_back(reply);
            }
            self.publish(&s);
        }
        self.drive();
    }

    /// Answer the property buffer at `addr`. False if it could not be read.
    fn property(&self, addr: u64) -> bool {
        let Some(space) = self.space() else {
            return false;
        };
        let attrs = self.attrs();
        let mut head = [0u8; 4];
        if space.read_bytes(addr, &mut head, attrs).is_err() {
            return false;
        }
        let size = u32::from_le_bytes(head).clamp(8, MAX_BUFFER) as usize;
        let mut buf = vec![0u8; size];
        if space.read_bytes(addr, &mut buf, attrs).is_err() {
            return false;
        }
        if rd(&buf, 4) == 0 {
            self.vchiq_handoff(&mut buf);
            let mut s = self.state.lock();
            self.board.property(&mut s, &mut buf);
            self.publish(&s);
        } else {
            // Not a request: the only request code is zero.
            wr(&mut buf, 4, RESPONSE_ERROR);
        }
        space.write_bytes(addr, &buf, attrs).is_ok()
    }

    /// Answer a VCHIQ hand-off tag, if the request has one, by giving the
    /// slot memory to the linked `bcm2835.vchiq`. Outside the state lock: the
    /// VideoCore end reads and writes guest memory and its own lock.
    fn vchiq_handoff(&self, buf: &mut [u8]) {
        let (list, _) = tags(buf);
        for tag in list.iter().filter(|t| t.id == VCHIQ_INIT) {
            let peer = self.vchiq.lock().clone();
            // With nothing linked the tag stays unanswered, as a firmware
            // without VCHIQ leaves it.
            if let Some(peer) = peer {
                let status = peer.handoff(tag.arg(buf, 0));
                tag.respond_words(buf, &[status]);
            }
        }
    }

    /// Answer the channel-1 structure at `addr`.
    fn legacy(&self, addr: u64) -> Option<bool> {
        let space = self.space()?;
        let attrs = self.attrs();
        let mut buf = [0u8; 40];
        space.read_bytes(addr, &mut buf, attrs).ok()?;
        let ok = {
            let mut s = self.state.lock();
            let ok = self.board.legacy(&mut s, &mut buf);
            self.publish(&s);
            ok
        };
        space.write_bytes(addr, &buf, attrs).ok()?;
        Some(ok)
    }

    fn read_register(&self, offset: u64, debug: bool) -> u32 {
        let mut s = self.state.lock();
        match offset {
            MB0_READ => {
                if debug {
                    s.fifo.front().copied().unwrap_or(0)
                } else {
                    s.fifo.pop_front().unwrap_or(0)
                }
            }
            MB0_PEEK => s.fifo.front().copied().unwrap_or(0),
            MB0_STATUS => status(s.fifo.len()),
            MB0_CONFIG => s.config0,
            // Mailbox 1 is the VideoCore's to drain, and it always has; it is
            // full only while the VideoCore cannot answer.
            MB1_STATUS => {
                if s.fifo.len() >= FIFO_DEPTH {
                    STATUS_FULL | STATUS_EMPTY
                } else {
                    STATUS_EMPTY
                }
            }
            MB1_CONFIG => s.config1,
            // Every word in mailbox 0 came from the VideoCore, sender 0.
            MB0_SENDER => 0,
            // The other sender, mailbox 1's data word and peek, and the gaps.
            _ => 0,
        }
    }
}

fn status(len: usize) -> u32 {
    let mut v = 0;
    if len == 0 {
        v |= STATUS_EMPTY;
    }
    if len >= FIFO_DEPTH {
        v |= STATUS_FULL;
    }
    v
}

struct Port {
    shared: Arc<Shared>,
}

impl fmt::Debug for Port {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Port")
    }
}

impl MemOps for Port {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        let v = self.shared.read_register(offset & !3, attrs.debug);
        dst.copy_from_slice(&v.to_le_bytes());
        if !attrs.debug && offset & !3 == MB0_READ {
            self.shared.drive();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debugger's write to mailbox 1 would be a request to the
            // VideoCore; that cannot be made harmless.
            return Err(BusError::BadAccess);
        }
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        match offset & !3 {
            MB1_WRITE => self.shared.request(v),
            MB0_CONFIG => {
                self.shared.state.lock().config0 = v;
                self.shared.drive();
            }
            MB1_CONFIG => self.shared.state.lock().config1 = v,
            // Mailbox 0's data word is the VideoCore's to write.
            _ => {}
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// The geometry and format the framebuffer is in, for a host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct FbInfo {
    /// Visible width in pixels.
    pub width: u32,
    /// Visible height in pixels.
    pub height: u32,
    /// Bits per pixel.
    pub depth: u32,
    /// Bytes per row.
    pub pitch: u32,
    /// The ARM physical base, zero while nothing is allocated.
    pub base: u32,
    /// The allocation's size in bytes, zero while nothing is allocated.
    pub size: u32,
    /// 1 if red is in the low byte (RGB), 0 if blue is (BGR).
    pub order: u32,
}

/// The mailbox and the VideoCore model behind it.
#[derive(Debug)]
pub struct Mbox {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The `bcm2835.vchiq` the hand-off tag goes to, by path.
    vchiq: Option<String>,
}

impl Mbox {
    /// Validate `props` and build the device. See [`CLASS`] for the
    /// properties.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or ill-typed property,
    /// [`Error::Config`] for a GPU split larger than the RAM or a malformed
    /// MAC address.
    pub fn new(props: &Props) -> Result<Mbox> {
        let mut r = props.reader();
        let ram_size = r.or_size("ram-size", 512 << 20)?;
        let gpu_mem = r.or_size("gpu-mem", 64 << 20)?;
        let revision = r.or_range("board-revision", 0x0090_0093u64, 0..=u64::from(u32::MAX))?;
        let model = r.or_range("board-model", 0u64, 0..=u64::from(u32::MAX))?;
        let serial: u64 = r.or("serial", 0x0000_0000_1234_5678)?;
        let mac = r.optional_str("mac")?;
        let firmware_revision =
            r.or_range("firmware-revision", 0x6000_0000u64, 0..=u64::from(u32::MAX))?;
        let cmdline = String::from(r.or_str("cmdline", "")?);
        let dma_mask = r.or_range("dma-channels", 0x7f35u64, 0..=0xffff)?;
        let arm_hz = r.or_range("arm-hz", 1_000_000_000u64, 1..=u64::from(u32::MAX))?;
        let core_hz = r.or_range("core-hz", 400_000_000u64, 1..=u64::from(u32::MAX))?;
        let emmc_hz = r.or_range("emmc-hz", 250_000_000u64, 1..=u64::from(u32::MAX))?;
        let uart_hz = r.or_range("uart-hz", 48_000_000u64, 1..=u64::from(u32::MAX))?;
        let fb_alias = r.or_range("fb-alias", 0u64, 0..=u64::from(u32::MAX))?;
        let bus_alias = r.or_range("bus-alias", 0x4000_0000u64, 0..=u64::from(u32::MAX))?;
        let width = r.or_range("width", 640u64, 1..=u64::from(MAX_DIM))?;
        let height = r.or_range("height", 480u64, 1..=u64::from(MAX_DIM))?;
        let depth = r.or("depth", 16u64)?;
        let vchiq = r.optional_link("vchiq")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        if ram_size > 1 << 30 || gpu_mem == 0 || gpu_mem >= ram_size {
            return Err(Error::Config {
                at: String::from("gpu-mem"),
                message: alloc::format!(
                    "the GPU's share ({gpu_mem} bytes) must be non-zero and smaller than the RAM \
                     ({ram_size} bytes, at most 1 GiB)"
                ),
            });
        }
        if !valid_depth(depth as u32) {
            return Err(Error::Config {
                at: String::from("depth"),
                message: String::from("the default depth must be 8, 16, 24 or 32"),
            });
        }
        let mac = match mac {
            Some(text) => parse_mac(text)?,
            // A locally administered address derived from the serial, so two
            // boards with different serials differ.
            None => {
                let s = (serial as u32).to_be_bytes();
                [0x02, 0x00, s[0], s[1], s[2], s[3]]
            }
        };
        let mut rates = [0u32; CLOCKS];
        rates[1] = emmc_hz as u32;
        rates[2] = uart_hz as u32;
        rates[3] = arm_hz as u32;
        rates[4] = core_hz as u32;
        rates[5] = 300_000_000; // V3D
        rates[6] = 300_000_000; // H264
        rates[7] = 300_000_000; // ISP
        rates[8] = 450_000_000; // SDRAM
        rates[9] = 25_200_000; // PIXEL: a 640x480 dot clock
        rates[10] = 100_000_000; // PWM
        let board = Board {
            ram_size: ram_size as u32,
            gpu_mem: gpu_mem as u32,
            revision: revision as u32,
            model: model as u32,
            serial,
            mac,
            firmware_revision: firmware_revision as u32,
            cmdline,
            dma_mask: dma_mask as u32,
            default_rates: rates,
            arm_max: arm_hz as u32,
            fb_alias: fb_alias as u32,
            bus_alias: bus_alias as u32,
            default_width: width as u32,
            default_height: height as u32,
            default_depth: depth as u32,
        };
        let state = State::reset(&board);
        let shared = Arc::new(Shared {
            board,
            state: Mutex::with_rank(LockRank::DEVICE, state),
            irq: Mutex::with_rank(LockRank::LEAF, None),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            requester: Mutex::with_rank(LockRank::LEAF, RequesterId::ANONYMOUS),
            vchiq: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::new(Port {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Ok(Mbox {
            shared,
            region,
            vchiq,
        })
    }

    /// Give it the space property buffers and the framebuffer live in, as
    /// `bind` does from a machine.
    pub fn attach_space(&self, space: &Arc<AddressSpace>) {
        *self.shared.bus.lock() = Some(Arc::downgrade(space));
    }

    /// Frames since the machine started: the tick of the frame clock.
    #[must_use]
    pub fn frames(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    /// Whether the mailbox interrupt is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.shared.state.lock().irq()
    }

    /// The framebuffer's current geometry.
    #[must_use]
    pub fn fb_info(&self) -> FbInfo {
        let fb = self.shared.state.lock().fb;
        FbInfo {
            width: fb.phys_w,
            height: fb.phys_h,
            depth: fb.depth,
            pitch: fb.pitch(),
            base: fb.base,
            size: fb.size,
            order: fb.order,
        }
    }

    /// The visible picture as RGB888, row-major: black while nothing is
    /// allocated or the screen is blanked. Reads guest memory with debug
    /// attributes, so it disturbs nothing.
    #[must_use]
    pub fn read_frame(&self) -> (u32, u32, Vec<[u8; 3]>) {
        let fb = self.shared.state.lock().fb;
        let (w, h) = (fb.phys_w, fb.phys_h);
        let mut pixels = vec![[0u8; 3]; w as usize * h as usize];
        let space = self.shared.space();
        let (Some(space), true, 0) = (space, fb.allocated(), fb.blank & 1) else {
            return (w, h, pixels);
        };
        let attrs = MemAttrs {
            debug: true,
            ..self.shared.attrs()
        };
        let bpp = fb.depth.div_ceil(8) as usize;
        let pitch = u64::from(fb.pitch());
        let end = u64::from(fb.base) + u64::from(fb.size);
        let mut line = vec![0u8; w as usize * bpp];
        for (y, row) in pixels.chunks_mut(w as usize).enumerate() {
            let at = u64::from(fb.base)
                + (u64::from(fb.yoff) + y as u64) * pitch
                + u64::from(fb.xoff) * bpp as u64;
            // Only what lies inside the allocation is shown.
            let len = (end.saturating_sub(at)).min(line.len() as u64) as usize;
            line.fill(0);
            if len > 0 && space.read_bytes(at, &mut line[..len], attrs).is_err() {
                line.fill(0);
            }
            for (x, px) in row.iter_mut().enumerate() {
                *px = decode(&fb, &line[x * bpp..x * bpp + bpp]);
            }
        }
        (w, h, pixels)
    }
}

/// One pixel to RGB888.
fn decode(fb: &Fb, b: &[u8]) -> [u8; 3] {
    let rgb = fb.order == 1;
    let swap = |p: [u8; 3]| if rgb { p } else { [p[2], p[1], p[0]] };
    match fb.depth {
        8 => {
            let e = fb.palette[b[0] as usize].to_le_bytes();
            [e[0], e[1], e[2]]
        }
        16 => {
            let v = u16::from_le_bytes([b[0], b[1]]);
            let hi = ((v >> 11) & 0x1f) as u8;
            let mid = ((v >> 5) & 0x3f) as u8;
            let lo = (v & 0x1f) as u8;
            let (hi, mid, lo) = (
                (hi << 3) | (hi >> 2),
                (mid << 2) | (mid >> 4),
                (lo << 3) | (lo >> 2),
            );
            // In 565 the top field is red for RGB order.
            if rgb { [hi, mid, lo] } else { [lo, mid, hi] }
        }
        _ => swap([b[0], b[1], b[2]]),
    }
}

fn parse_mac(text: &str) -> Result<[u8; 6]> {
    let err = || Error::Config {
        at: String::from("mac"),
        message: alloc::format!("`{text}` is not a MAC address (six hex bytes, `:`-separated)"),
    };
    let mut out = [0u8; 6];
    let mut parts = text.split(':');
    for byte in &mut out {
        let part = parts.next().ok_or_else(err)?;
        *byte = u8::from_str_radix(part, 16).map_err(|_| err())?;
    }
    if parts.next().is_some() {
        return Err(err());
    }
    Ok(out)
}

/// The `bcm2835.mbox` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 ARM/VideoCore mailbox, with a behavioural model of the firmware's property interface and framebuffer",
    properties: &[
        PropertySpec {
            name: "ram-size",
            kind: ValueKind::Size,
            required: false,
            summary: "SDRAM on the board (default 512M)",
        },
        PropertySpec {
            name: "gpu-mem",
            kind: ValueKind::Size,
            required: false,
            summary: "the VideoCore's share at the top of SDRAM (default 64M); the ARM gets the rest from 0",
        },
        PropertySpec {
            name: "board-revision",
            kind: ValueKind::Uint,
            required: false,
            summary: "what Get board revision answers (default 0x900093, a Pi Zero v1.3)",
        },
        PropertySpec {
            name: "board-model",
            kind: ValueKind::Uint,
            required: false,
            summary: "what Get board model answers (default 0)",
        },
        PropertySpec {
            name: "serial",
            kind: ValueKind::Uint,
            required: false,
            summary: "the 64-bit board serial",
        },
        PropertySpec {
            name: "mac",
            kind: ValueKind::Str,
            required: false,
            summary: "the MAC address, `aa:bb:cc:dd:ee:ff`; default derived from the serial",
        },
        PropertySpec {
            name: "firmware-revision",
            kind: ValueKind::Uint,
            required: false,
            summary: "what Get firmware revision answers",
        },
        PropertySpec {
            name: "cmdline",
            kind: ValueKind::Str,
            required: false,
            summary: "what Get command line answers",
        },
        PropertySpec {
            name: "dma-channels",
            kind: ValueKind::Uint,
            required: false,
            summary: "the DMA channels left to the ARM, one bit each (default 0x7f35)",
        },
        PropertySpec {
            name: "arm-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the ARM clock, and its maximum (default 1 GHz)",
        },
        PropertySpec {
            name: "core-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the VideoCore core clock (default 400 MHz)",
        },
        PropertySpec {
            name: "emmc-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the EMMC base clock (default 250 MHz)",
        },
        PropertySpec {
            name: "uart-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the PL011's reference clock (default 48 MHz)",
        },
        PropertySpec {
            name: "fb-alias",
            kind: ValueKind::Uint,
            required: false,
            summary: "OR'd into the framebuffer base the property channel returns (default 0: physical)",
        },
        PropertySpec {
            name: "bus-alias",
            kind: ValueKind::Uint,
            required: false,
            summary: "OR'd into the framebuffer base channel 1 returns (default 0x40000000)",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "the framebuffer's width until the guest sets one (default 640)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "the framebuffer's height until the guest sets one (default 480)",
        },
        PropertySpec {
            name: "depth",
            kind: ValueKind::Uint,
            required: false,
            summary: "the framebuffer's depth until the guest sets one (default 16)",
        },
        PropertySpec {
            name: "vchiq",
            kind: ValueKind::Link,
            required: false,
            summary: "the `bcm2835.vchiq` the VCHIQ hand-off tag gives the slot memory to (default none: the tag goes unanswered)",
        },
    ],
    construct: |props| Ok(Box::new(Mbox::new(props)?)),
};

impl Device for Mbox {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // `irq` idles low and a fresh net is already low; the space arrives
        // in `Instance::bind`.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.shared.state.lock();
            *s = State::reset(&self.shared.board);
            self.shared.publish(&s);
        }
        self.shared.drive();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: String::from(port),
                message: String::from("the mailbox drives one pin, `irq`"),
            });
        }
        *self.shared.irq.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.shared.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        w.write_u8(s.fifo.len() as u8)?;
        for v in &s.fifo {
            w.write_u32(*v)?;
        }
        let fb = s.fb;
        for v in [
            s.config0,
            s.config1,
            fb.phys_w,
            fb.phys_h,
            fb.virt_w,
            fb.virt_h,
            fb.depth,
            fb.order,
            fb.alpha,
            fb.xoff,
            fb.yoff,
            fb.overscan[0],
            fb.overscan[1],
            fb.overscan[2],
            fb.overscan[3],
            fb.base,
            fb.size,
            fb.blank,
        ] {
            w.write_u32(v)?;
        }
        for v in fb.palette {
            w.write_u32(v)?;
        }
        for v in s.rates {
            w.write_u32(v)?;
        }
        for v in [s.clocks_on, s.power_on, s.leds[0], s.leds[1], s.turbo] {
            w.write_u32(v)?;
        }
        w.write_u64(self.shared.tick.load(Ordering::Relaxed))
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset(&self.shared.board);
        let n = r.read_u8()? as usize;
        if n > FIFO_DEPTH {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: alloc::format!(
                    "a snapshot holds {n} mailbox words, more than {FIFO_DEPTH}"
                ),
            });
        }
        for _ in 0..n {
            s.fifo.push_back(r.read_u32()?);
        }
        let mut words = [0u32; 18];
        for v in &mut words {
            *v = r.read_u32()?;
        }
        s.config0 = words[0];
        s.config1 = words[1];
        let fb = &mut s.fb;
        (fb.phys_w, fb.phys_h, fb.virt_w, fb.virt_h) = (words[2], words[3], words[4], words[5]);
        (fb.depth, fb.order, fb.alpha, fb.xoff, fb.yoff) =
            (words[6], words[7], words[8], words[9], words[10]);
        fb.overscan = [words[11], words[12], words[13], words[14]];
        (fb.base, fb.size, fb.blank) = (words[15], words[16], words[17]);
        for v in &mut fb.palette {
            *v = r.read_u32()?;
        }
        for v in &mut s.rates {
            *v = r.read_u32()?;
        }
        s.clocks_on = r.read_u32()?;
        s.power_on = r.read_u32()?;
        s.leds = [r.read_u32()?, r.read_u32()?];
        s.turbo = r.read_u32()?;
        let tick = r.read_u64()?;
        {
            let mut slot = self.shared.state.lock();
            *slot = s;
            self.shared.tick.store(tick, Ordering::Relaxed);
            self.shared.publish(&slot);
        }
        self.shared.drive();
        Ok(())
    }

    // -- lazily advanced: one tick per frame ---------------------------------

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        let s = self.shared.state.lock();
        if tick > self.shared.tick.load(Ordering::Relaxed) {
            self.shared.tick.store(tick, Ordering::Relaxed);
        }
        self.shared.publish(&s);
    }

    fn next_event_tick(&self) -> Option<u64> {
        let next = self.shared.next_event.load(Ordering::Relaxed);
        (next != NEVER).then_some(next)
    }

    fn attach_lazy(&self, _handle: LazyHandle) {
        // No register depends on the frame count, so no access has to catch
        // the device up first.
    }
}

impl Instance for Mbox {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "the VideoCore reads property buffers and scans the framebuffer out of memory, \
                 and needs that address space (`space = mem`)",
            ),
        })?;
        self.attach_space(space);
        *self.shared.requester.lock() = ctx.requester();
        if let Some(path) = &self.vchiq {
            let peer = ctx.export_as::<super::vchiq::VideoCore>(path, super::vchiq::VCHIQ_PORT)?;
            *self.shared.vchiq.lock() = Some(peer);
        }
        Ok(())
    }
}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Mbox::new(props)?)))
}

/// What the validator should know about `bcm2835.mbox`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    let word = u64::from(u32::MAX);
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("ram-size", ValueKind::Size))
        .prop(PropSchema::new("gpu-mem", ValueKind::Size))
        .prop(PropSchema::new("board-revision", ValueKind::Uint).range(0, word))
        .prop(PropSchema::new("board-model", ValueKind::Uint).range(0, word))
        .prop(PropSchema::new("serial", ValueKind::Uint))
        .prop(PropSchema::new("mac", ValueKind::Str))
        .prop(PropSchema::new("firmware-revision", ValueKind::Uint).range(0, word))
        .prop(PropSchema::new("cmdline", ValueKind::Str))
        .prop(PropSchema::new("dma-channels", ValueKind::Uint).range(0, 0xffff))
        .prop(PropSchema::new("arm-hz", ValueKind::Uint).range(1, word))
        .prop(PropSchema::new("core-hz", ValueKind::Uint).range(1, word))
        .prop(PropSchema::new("emmc-hz", ValueKind::Uint).range(1, word))
        .prop(PropSchema::new("uart-hz", ValueKind::Uint).range(1, word))
        .prop(PropSchema::new("fb-alias", ValueKind::Uint).range(0, word))
        .prop(PropSchema::new("bus-alias", ValueKind::Uint).range(0, word))
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, u64::from(MAX_DIM)))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, u64::from(MAX_DIM)))
        .prop(PropSchema::new("depth", ValueKind::Uint).range(8, 32))
        .prop(PropSchema::new("vchiq", ValueKind::Link))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests;
