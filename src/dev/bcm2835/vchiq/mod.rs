//! VCHIQ: the VideoCore's end of the ARM ↔ VideoCore message queue, and the
//! MMAL camera service behind it — a named high-level boundary.
//!
//! On a Raspberry Pi the camera is not the ARM's. The sensor sits on the
//! VideoCore's CSI-2 receiver (Unicam), its Bayer output goes through the
//! VideoCore's ISP, and the closed firmware (`start_x.elf`) drives all of it;
//! the ARM asks for pictures through **MMAL** components (`ril.camera`,
//! `ril.video_splitter`, …) whose messages travel over **VCHIQ**, a pair of
//! message rings in ARM memory with a doorbell each way. There is no
//! register-level camera to model on the ARM side, and the VideoCore program
//! is not ours to run, so this device stands in for the firmware at that
//! boundary, as `bcm2835.mbox` does for the property interface: it answers
//! VCHIQ and MMAL the way the firmware is seen to, and fills camera buffers
//! from a [`Scene`] — the same host input
//! the parallel-port sensors read. **This is a recorded shortcut**
//! (`docs/platforms/raspi0.md`): nothing below the MMAL boundary (CSI-2,
//! Unicam, the ISP, the sensor's I²C) exists in this model.
//!
//! # Where the protocol comes from
//!
//! Two halves, two sources.
//!
//! * **MMAL**, the message set between a client and the VideoCore's MMAL
//!   worker — message ids, the reply structures, the port, format and buffer
//!   header layouts, parameter ids and their structures, encodings — is from
//!   the Raspberry Pi `userland` repository's public headers,
//!   `interface/mmal/vc/mmal_vc_msgs.h`, `interface/mmal/mmal_*.h` and
//!   `interface/vchiq_arm/vchiq_if.h`/`vchiq_cfg.h`, read as protocol
//!   documentation under their BSD 3-clause licence:
//!
//!   > Copyright (c) 2012, Broadcom Europe Ltd. All rights reserved.
//!   > Redistribution and use in source and binary forms, with or without
//!   > modification, are permitted provided that the following conditions are
//!   > met: Redistributions of source code must retain the above copyright
//!   > notice, this list of conditions and the following disclaimer. […]
//!   > Neither the name of the copyright holder nor the names of its
//!   > contributors may be used to endorse or promote products derived from
//!   > this software without specific prior written permission.
//!
//!   (the full notice is reproduced in `docs/platforms/raspi0.md`). Which
//!   components and parameters a client actually uses is from picamera 1.13
//!   (BSD 3-clause, Copyright 2013-2015 Dave Jones), the library SeedSigner
//!   drives the camera through.
//! * **The VCHIQ slot protocol** — the shared memory the ARM lays out, the
//!   handshake that brings it up, the message header's `msgid` encoding, the
//!   doorbell registers — is described nowhere permissively licensed (its
//!   only implementations are the Linux kernel's driver and the closed
//!   firmware, neither of which was opened). It was **learnt black-box** by
//!   booting the SeedSigner OS 0.8.7 image and reading what its kernel wrote:
//!   the slot memory it hands over, the words it changes, the registers it
//!   touches, and which answers it accepts. The section below is that record.
//!
//! No Linux, firmware, QEMU or other emulator source of any licence was
//! consulted (`ROADMAP.md` §1).
//! # The slot protocol, as observed
//!
//! **The hand-off.** The kernel allocates the slot memory itself, fills in
//! slot zero, and passes its bus address in the mailbox property tag
//! `0x00048010` (answered by `bcm2835.mbox`, which forwards the word here and
//! answers with the status this device returns: zero, taken). Until the
//! VideoCore's half of slot zero says it is initialised, the kernel's VCHIQ
//! probe reports `remote->initialised != 1` and gives up.
//!
//! **Slot zero** is the first 4 KiB slot. Words, as the kernel leaves them:
//!
//! | Offset | Contents |
//! | --- | --- |
//! | `0x000` | `'VCHI'` (`0x56434849`, `vchiq_cfg.h`'s magic) |
//! | `0x004` | version 8 (low half), minimum version 3 (high half) |
//! | `0x008` | `0x508`: the size of slot zero's structure |
//! | `0x00c` | `0x1000`: the slot size |
//! | `0x010` | 128, `0x014` 64: total slots and slots a side (`vchiq_cfg.h`'s maxima) |
//! | `0x018` | a bus address and a count (64): the kernel's bulk fragment buffers |
//! | `0x020` | the **VideoCore's** shared state, `0x174` bytes |
//! | `0x194` | the **ARM's** shared state, the same shape |
//! | `0x308` | 128 words, one a slot |
//!
//! A shared state, read off the ARM's (which the kernel initialises in full)
//! and the VideoCore's (of which it fills only the slot range):
//!
//! | Offset | Contents |
//! | --- | --- |
//! | `0x00` | initialised: 1 once that side is up |
//! | `0x04`, `0x08` | first and last slot this side transmits in (the VideoCore 2–32, the ARM 34–64) |
//! | `0x0c` | this side's synchronous slot (1, 33) |
//! | `0x10` | *trigger* event: armed, fired, a spare word |
//! | `0x1c` | tx position: bytes this side has ever written into its stream |
//! | `0x20` | *recycle* event |
//! | `0x2c` | slots available to the transmitter: starts at the slot count (31) and is bumped by the receiver as it hands each slot back |
//! | `0x30`, `0x3c` | *sync trigger* and *sync release* events (the latter starts fired) |
//! | `0x48` | 64 words: the slot queue — which slot holds each 4 KiB of the stream, appended to as slots are handed back |
//! | `0x148` | 11 words of debug counters, the first the count (11) |
//!
//! **Events.** A side signals the other by setting the other's event
//! `fired` word to 1 and — only if that event's `armed` word is set — ringing
//! the doorbell. The kernel arms its own events and leaves the VideoCore's to
//! the VideoCore: with them unarmed it updates `fired` and never rings, so
//! this side arms all three at initialisation as the kernel arms its own.
//!
//! **Doorbells.** In the window at `0x7e00b840`: the ARM rings the VideoCore
//! by writing offset `0x08`; the VideoCore's doorbell to the ARM is the ARM
//! basic interrupt 2 (Peripherals §7.5, "ARM Doorbell 0"; the device tree's
//! `interrupts = <0 2>`), which the kernel acknowledges by reading offset
//! `0x00`. The value read is not otherwise inspected as far as the kernel's
//! behaviour shows; this model returns 4 while rung.
//!
//! **Messages.** Each is an 8-byte header — `msgid`, then the payload size
//! (`VCHIQ_HEADER_T` in `vchiq_if.h`) — and the payload, the whole padded to
//! 8 bytes; a message never straddles a slot, and the rest of a slot that
//! cannot take the next one is filled with a padding message (type 0).
//! `msgid` is `type << 24 | source port << 12 | destination port`. Types seen
//! from the kernel and accepted back by it:
//!
//! | Type | Name | Payload |
//! | --- | --- | --- |
//! | 0 | padding | ignored |
//! | 1 | connect | none, either way |
//! | 2 | open | the service fourcc (big-endian characters), client id, version and minimum version (16 bits each) |
//! | 3 | open ack | none needed: the kernel takes the open as accepted (a version word changes nothing it does) |
//! | 4 | close | none; the reply to an open the VideoCore refuses, and the answer to the ARM's |
//! | 5 | data | the service's message |
//! | 6 | bulk receive | the ARM wants the next bulk transfer of that service: a page list's bus address and the buffer size |
//! | 8 | bulk receive done | the byte count written |
//!
//! Type 7 (bulk transmit, the ARM sending) and 9 (its acknowledgement) are
//! inferred from the numbering and handled the same way the other direction
//! is; nothing SeedSigner runs has sent one.
//!
//! **Slots and recycling.** A side writes into the slot its own slot queue
//! names for the current 4 KiB of its stream; the receiver, once it has read
//! past a slot, appends that slot to the sender's queue, bumps the sender's
//! available count and fires the sender's *recycle* event. The kernel recycles
//! the VideoCore's slots the same way, so this side writes only while its
//! position is below that count, and holds messages until it is.
//!
//! **Bulk transfers** move a buffer outside the slots. The ARM sends *bulk
//! receive* with a page list it built for the buffer: the length, a type and
//! the offset into the first page (16 bits each), then one word per run of
//! pages, the run's first page address with the run length less one in the
//! low 12 bits. Type 2 and up says the buffer's edges are not on 32-byte
//! cache lines: the partial line at the start goes to bytes 0–31, and the one
//! at the end to bytes 32–63, of fragment `type − 2` in the area slot zero
//! names (64 bytes each), and the kernel copies them into place itself. The
//! VideoCore writes the data and answers *bulk receive done* with the count.
//! Bulk transfers of one service are matched in order: the MMAL worker queues
//! the payload behind the `BUFFER_TO_HOST` message that announces it.
//!
//! # Time
//!
//! A message is answered **inside the doorbell write**, as `bcm2835.mbox`
//! answers a property request inside the mailbox write: deterministic, and
//! the firmware's microseconds are not something a client can rely on.
//! Frames are what take time: the device is lazily advanced on its clock and
//! publishes the tick of the next frame of the camera port that is streaming,
//! at that port's frame rate.
//!
//! # Not modelled
//!
//! The synchronous slot (no service here uses it), the `REMOTE_USE` power
//! dance (the kernel never asked), zero-copy buffers and the shared-memory
//! service's allocations (accepted, unused), every MMAL component a camera
//! client does not use, video encoding, and anything below the MMAL boundary.

mod jpeg;
mod mmal;

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::String;
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::any::Any;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireSource};
use crate::dev::camera::Image;
use crate::dev::camera::scene::{self, DEFAULT_SCENE, Scene};
use crate::machine::realize::{BindCtx, Instance};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.vchiq";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The export `bcm2835.mbox` reaches the VideoCore end through, for the
/// hand-off tag. Transported as [`Export::Opaque`] holding a [`VideoCore`].
pub const VCHIQ_PORT: ExportId = ExportId(0x5500);

/// How much address space the doorbell window answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x40;

/// The ARM's doorbell (bus `0x7e00b840`): read to answer it.
pub const BELL0: u64 = 0x00;
/// The VideoCore's doorbell (bus `0x7e00b848`): the ARM writes it to ring.
pub const BELL2: u64 = 0x08;

/// What a read of [`BELL0`] returns while rung.
const BELL0_RUNG: u32 = 4;

/// The one output pin: the ARM's doorbell interrupt.
pub const IRQ_PIN: &str = "irq";

const NEVER: u64 = u64::MAX;

const SLOT: u32 = 4096;
const MAGIC: u32 = u32::from_be_bytes(*b"VCHI");
/// Slot zero: the slot size, the fragment area, the two shared states.
const SZ_SLOT_SIZE: u64 = 0x0c;
const SZ_FRAGMENTS: u64 = 0x18;
const MASTER: u64 = 0x20;
const SLAVE: u64 = 0x194;
/// A shared state.
const ST_INITIALISED: u64 = 0x00;
const ST_SLOT_FIRST: u64 = 0x04;
const ST_SLOT_LAST: u64 = 0x08;
const ST_TRIGGER: u64 = 0x10;
const ST_TX_POS: u64 = 0x1c;
const ST_RECYCLE: u64 = 0x20;
const ST_SLOT_QUEUE_RECYCLE: u64 = 0x2c;
const ST_SYNC_TRIGGER: u64 = 0x30;
const ST_SYNC_RELEASE: u64 = 0x3c;
const ST_SLOT_QUEUE: u64 = 0x48;
const ST_DEBUG: u64 = 0x148;
/// How many slot-queue entries a side has.
const QUEUE_LEN: u32 = 64;
/// An event: armed, then fired.
const EV_ARMED: u64 = 0;
const EV_FIRED: u64 = 4;
/// A fragment: two 32-byte cache lines.
const FRAGMENT: u64 = 64;
const CACHE_LINE: u32 = 32;

/// Message types (`msgid >> 24`).
const MSG_PADDING: u32 = 0;
const MSG_CONNECT: u32 = 1;
const MSG_OPEN: u32 = 2;
const MSG_OPENACK: u32 = 3;
const MSG_CLOSE: u32 = 4;
const MSG_DATA: u32 = 5;
const MSG_BULK_RX: u32 = 6;
const MSG_BULK_TX: u32 = 7;
const MSG_BULK_RX_DONE: u32 = 8;
const MSG_BULK_TX_DONE: u32 = 9;

const fn msgid(ty: u32, src: u32, dst: u32) -> u32 {
    (ty << 24) | ((src & 0xfff) << 12) | (dst & 0xfff)
}

/// What a service on the VideoCore end is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ServiceKind {
    /// `mmal`: the MMAL worker.
    Mmal,
    /// `GCMD`: general commands, each answered "done, nothing to say".
    Gencmd,
    /// `SMEM`: the shared-memory service, opened by the kernel's `vc-sm-cma`
    /// and otherwise unused without zero copy.
    Smem,
}

impl ServiceKind {
    fn of(fourcc: u32) -> Option<ServiceKind> {
        match &fourcc.to_be_bytes() {
            b"mmal" => Some(ServiceKind::Mmal),
            b"GCMD" => Some(ServiceKind::Gencmd),
            b"SMEM" => Some(ServiceKind::Smem),
            _ => None,
        }
    }
}

/// One open service.
#[derive(Debug)]
struct Service {
    fourcc: u32,
    vc_port: u32,
    arm_port: u32,
    kind: ServiceKind,
    mmal: mmal::Mmal,
    /// Payloads this side has announced and the ARM has not yet asked for.
    tx_bulks: VecDeque<Vec<u8>>,
    /// Bulk receives the ARM queued before there was anything to send:
    /// `(page list, size)`.
    rx_wanted: VecDeque<(u32, u32)>,
}

/// A message waiting for room in the VideoCore's slots.
#[derive(Debug, Clone)]
struct Out {
    msgid: u32,
    body: Vec<u8>,
}

/// The VideoCore's side of the protocol: everything but the plumbing.
#[derive(Debug, Default)]
struct Core {
    clock_hz: u64,
    /// Slot zero's bus address; zero until the hand-off.
    base: u64,
    /// Bytes this side has written into its stream.
    vc_tx: u32,
    /// Bytes of the ARM's stream this side has read.
    arm_rx: u32,
    next_port: u32,
    services: Vec<Service>,
    outq: VecDeque<Out>,
    /// The device's own tick, and the next frame's.
    tick: u64,
    next_frame: u64,
    /// Frames produced.
    frames: u64,
    /// Whether the ARM's doorbell is to be rung. Transient: never saved.
    ring: bool,
}

/// Guest memory as the VideoCore sees it, by bus address.
struct Mem {
    space: Arc<AddressSpace>,
}

impl Mem {
    fn rd(&self, a: u64) -> u32 {
        let mut b = [0u8; 4];
        let _ = self.space.read_bytes(a, &mut b, MemAttrs::DEFAULT);
        u32::from_le_bytes(b)
    }

    fn wr(&self, a: u64, v: u32) {
        let _ = self
            .space
            .write_bytes(a, &v.to_le_bytes(), MemAttrs::DEFAULT);
    }

    fn read(&self, a: u64, buf: &mut [u8]) {
        let _ = self.space.read_bytes(a, buf, MemAttrs::DEFAULT);
    }

    fn write(&self, a: u64, buf: &[u8]) {
        let _ = self.space.write_bytes(a, buf, MemAttrs::DEFAULT);
    }
}

impl Core {
    fn new(clock_hz: u64) -> Core {
        Core {
            clock_hz,
            next_port: 1,
            next_frame: NEVER,
            ..Core::default()
        }
    }

    /// The bus address of byte `pos` of `side`'s stream.
    fn slot_addr(&self, mem: &Mem, side: u64, pos: u32) -> u64 {
        let index = u64::from((pos / SLOT) % QUEUE_LEN);
        let slot = mem.rd(self.base + side + ST_SLOT_QUEUE + 4 * index);
        self.base + u64::from(slot) * u64::from(SLOT) + u64::from(pos % SLOT)
    }

    /// Take the ARM's slot memory and bring the VideoCore's half up.
    fn init(&mut self, mem: &Mem, base: u64) -> u32 {
        if mem.rd(base) != MAGIC || mem.rd(base + SZ_SLOT_SIZE) != SLOT {
            return 1;
        }
        let (clock_hz, tick) = (self.clock_hz, self.tick);
        *self = Core::new(clock_hz);
        self.tick = tick;
        self.base = base;
        let m = base + MASTER;
        let first = mem.rd(m + ST_SLOT_FIRST);
        let last = mem.rd(m + ST_SLOT_LAST);
        let mut n = 0u32;
        for slot in first..=last.min(first.saturating_add(QUEUE_LEN - 1)) {
            mem.wr(m + ST_SLOT_QUEUE + 4 * u64::from(n), slot);
            n += 1;
        }
        mem.wr(m + ST_TX_POS, 0);
        mem.wr(m + ST_SLOT_QUEUE_RECYCLE, n);
        for ev in [ST_TRIGGER, ST_RECYCLE, ST_SYNC_TRIGGER] {
            mem.wr(m + ev + EV_ARMED, 1);
            mem.wr(m + ev + EV_FIRED, 0);
        }
        mem.wr(m + ST_SYNC_RELEASE + EV_ARMED, 0);
        mem.wr(m + ST_SYNC_RELEASE + EV_FIRED, 1);
        mem.wr(m + ST_DEBUG, 11);
        mem.wr(m + ST_INITIALISED, 1);
        0
    }

    /// Everything the ARM has posted since last time.
    fn poll(&mut self, mem: &Mem) {
        if self.base == 0 {
            return;
        }
        let m = self.base + MASTER;
        let s = self.base + SLAVE;
        for ev in [ST_TRIGGER, ST_RECYCLE, ST_SYNC_TRIGGER] {
            mem.wr(m + ev + EV_FIRED, 0);
        }
        let tx = mem.rd(s + ST_TX_POS);
        let mut recycled = false;
        // Bounded: a corrupt position cannot spin the emulator.
        let mut budget = QUEUE_LEN * SLOT;
        while self.arm_rx != tx && budget > 0 {
            let at = self.slot_addr(mem, SLAVE, self.arm_rx);
            let id = mem.rd(at);
            let size = mem.rd(at + 4).min(SLOT - 8 - self.arm_rx % SLOT);
            let mut body = vec![0u8; size as usize];
            mem.read(at + 8, &mut body);
            let before = self.arm_rx;
            let stride = (8 + size + 7) & !7;
            self.arm_rx = self.arm_rx.wrapping_add(stride);
            budget = budget.saturating_sub(stride);
            self.message(mem, id, &body);
            if before / SLOT != self.arm_rx / SLOT {
                // Read past that slot: hand it back.
                let index = u64::from((before / SLOT) % QUEUE_LEN);
                let slot = mem.rd(s + ST_SLOT_QUEUE + 4 * index);
                let r = mem.rd(s + ST_SLOT_QUEUE_RECYCLE);
                mem.wr(s + ST_SLOT_QUEUE + 4 * u64::from(r % QUEUE_LEN), slot);
                mem.wr(s + ST_SLOT_QUEUE_RECYCLE, r.wrapping_add(1));
                recycled = true;
            }
        }
        if recycled {
            self.signal(mem, s + ST_RECYCLE);
        }
        self.reschedule();
        self.flush(mem);
    }

    /// Fire one of the ARM's events, and ring if it is armed.
    fn signal(&mut self, mem: &Mem, event: u64) {
        mem.wr(event + EV_FIRED, 1);
        if mem.rd(event + EV_ARMED) != 0 {
            self.ring = true;
        }
    }

    fn message(&mut self, mem: &Mem, id: u32, body: &[u8]) {
        let ty = id >> 24;
        let src = (id >> 12) & 0xfff;
        let dst = id & 0xfff;
        let w = |i: usize| -> u32 {
            body.get(i * 4..i * 4 + 4)
                .map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        };
        match ty {
            MSG_CONNECT => self.send(msgid(MSG_CONNECT, 0, 0), Vec::new()),
            MSG_OPEN => {
                let fourcc = w(0);
                match ServiceKind::of(fourcc) {
                    Some(kind) => {
                        let vc_port = self.next_port;
                        self.next_port = (self.next_port % 0xfff) + 1;
                        self.services.push(Service {
                            fourcc,
                            vc_port,
                            arm_port: src,
                            kind,
                            mmal: mmal::Mmal::new(),
                            tx_bulks: VecDeque::new(),
                            rx_wanted: VecDeque::new(),
                        });
                        self.send(msgid(MSG_OPENACK, vc_port, src), Vec::new());
                    }
                    // No such service: refuse it.
                    None => self.send(msgid(MSG_CLOSE, 0, src), Vec::new()),
                }
            }
            MSG_CLOSE => {
                self.services.retain(|s| s.vc_port != dst);
                self.send(msgid(MSG_CLOSE, dst, src), Vec::new());
            }
            MSG_DATA => {
                let Some(svc) = self.services.iter_mut().find(|s| s.vc_port == dst) else {
                    return;
                };
                let mut out = Vec::new();
                match svc.kind {
                    ServiceKind::Mmal => svc.mmal.data(body, &mut out),
                    // Status 0 and no response text.
                    ServiceKind::Gencmd => out.push(mmal::Reply {
                        msg: vec![0; 4],
                        bulk: None,
                    }),
                    ServiceKind::Smem => {}
                }
                let (vc, arm) = (svc.vc_port, svc.arm_port);
                self.deliver(mem, vc, arm, out);
            }
            MSG_BULK_RX => {
                let (list, size) = (w(0), w(1));
                let Some(svc) = self.services.iter_mut().find(|s| s.vc_port == dst) else {
                    return;
                };
                match svc.tx_bulks.pop_front() {
                    Some(data) => {
                        let (vc, arm) = (svc.vc_port, svc.arm_port);
                        let n = self.write_pagelist(mem, list, &data);
                        self.send(msgid(MSG_BULK_RX_DONE, vc, arm), n.to_le_bytes().to_vec());
                    }
                    None => svc.rx_wanted.push_back((list, size)),
                }
            }
            MSG_BULK_TX => {
                // The ARM sending: take it (nothing here consumes host data)
                // and say so.
                let (list, size) = (w(0), w(1));
                let n = self.read_pagelist(mem, list).min(size);
                if let Some(svc) = self.services.iter().find(|s| s.vc_port == dst) {
                    let (vc, arm) = (svc.vc_port, svc.arm_port);
                    self.send(msgid(MSG_BULK_TX_DONE, vc, arm), n.to_le_bytes().to_vec());
                }
            }
            // Padding, and anything this model has never been sent.
            _ => {}
        }
    }

    /// Send a service's replies, queueing each bulk payload behind the
    /// message that announces it.
    fn deliver(&mut self, mem: &Mem, vc: u32, arm: u32, out: Vec<mmal::Reply>) {
        for r in out {
            self.send(msgid(MSG_DATA, vc, arm), r.msg);
            if let Some(data) = r.bulk {
                let Some(svc) = self.services.iter_mut().find(|s| s.vc_port == vc) else {
                    continue;
                };
                match svc.rx_wanted.pop_front() {
                    Some((list, _)) => {
                        let n = self.write_pagelist(mem, list, &data);
                        self.send(msgid(MSG_BULK_RX_DONE, vc, arm), n.to_le_bytes().to_vec());
                    }
                    None => svc.tx_bulks.push_back(data),
                }
            }
        }
    }

    /// The runs of a page list: `(bus address, bytes)` in order, the first
    /// starting at the list's offset, `length` bytes in all.
    fn runs(mem: &Mem, list: u64) -> (u32, u32, u32, Vec<(u64, u32)>) {
        let length = mem.rd(list);
        let word = mem.rd(list + 4);
        let (ty, offset) = (word & 0xffff, word >> 16);
        let mut runs = Vec::new();
        let mut left = length;
        let mut first = true;
        let mut i = 0;
        while left > 0 && i < 4096 {
            let e = mem.rd(list + 8 + 4 * i);
            i += 1;
            let start = u64::from(e & !0xfff) + if first { u64::from(offset & 0xfff) } else { 0 };
            let end = u64::from(e & !0xfff) + (u64::from(e & 0xfff) + 1) * u64::from(SLOT);
            first = false;
            let n = ((end - start).min(u64::from(left))) as u32;
            runs.push((start, n));
            left -= n;
        }
        (length, ty, offset, runs)
    }

    /// Write `data` where the page list says, the cache-line edges into the
    /// fragment the list names. Returns the count written.
    fn write_pagelist(&self, mem: &Mem, list: u32, data: &[u8]) -> u32 {
        let (length, ty, offset, runs) = Core::runs(mem, u64::from(list));
        let n = (length as usize).min(data.len());
        let mut done = 0;
        for (at, len) in runs {
            let len = (len as usize).min(n - done);
            mem.write(at, &data[done..done + len]);
            done += len;
        }
        if ty >= 2 {
            let frag = u64::from(mem.rd(self.base + SZ_FRAGMENTS)) + u64::from(ty - 2) * FRAGMENT;
            let head = (((CACHE_LINE - (offset % CACHE_LINE)) % CACHE_LINE) as usize).min(n);
            let tail = ((offset as usize + n) % CACHE_LINE as usize).min(n - head);
            mem.write(frag, &data[..head]);
            mem.write(frag + u64::from(CACHE_LINE), &data[n - tail..n]);
        }
        n as u32
    }

    /// How many bytes a page list holds (read and dropped).
    fn read_pagelist(&self, mem: &Mem, list: u32) -> u32 {
        Core::runs(mem, u64::from(list)).0
    }

    fn send(&mut self, id: u32, body: Vec<u8>) {
        self.outq.push_back(Out { msgid: id, body });
    }

    /// Write what fits into the VideoCore's slots, and tell the ARM.
    fn flush(&mut self, mem: &Mem) {
        if self.base == 0 {
            return;
        }
        let m = self.base + MASTER;
        let mut wrote = false;
        while let Some(out) = self.outq.front() {
            let stride = (8 + out.body.len() as u32 + 7) & !7;
            let off = self.vc_tx % SLOT;
            // The slot this position is in must have been handed back.
            let avail = mem.rd(m + ST_SLOT_QUEUE_RECYCLE);
            if (self.vc_tx / SLOT).wrapping_sub(avail) as i32 >= 0 {
                break;
            }
            let at = self.slot_addr(mem, MASTER, self.vc_tx);
            if off + stride > SLOT {
                // Pad out the slot; the message goes in the next.
                mem.wr(at, msgid(MSG_PADDING, 0, 0));
                mem.wr(at + 4, SLOT - off - 8);
                self.vc_tx = self.vc_tx.wrapping_add(SLOT - off);
                wrote = true;
                continue;
            }
            let Some(out) = self.outq.pop_front() else {
                break;
            };
            mem.wr(at, out.msgid);
            mem.wr(at + 4, out.body.len() as u32);
            mem.write(at + 8, &out.body);
            self.vc_tx = self.vc_tx.wrapping_add(stride);
            wrote = true;
        }
        if wrote {
            mem.wr(m + ST_TX_POS, self.vc_tx);
            self.signal(mem, self.base + SLAVE + ST_TRIGGER);
        }
    }

    /// One frame period of the camera port that is streaming, in ticks.
    fn period(&self) -> Option<u64> {
        let [num, den] = self.services.iter().find_map(|s| s.mmal.streaming_rate())?;
        Some((self.clock_hz * u64::from(den.max(1)) / u64::from(num.max(1))).max(1))
    }

    /// Start or stop the frame clock to match what MMAL now wants.
    fn reschedule(&mut self) {
        match self.period() {
            Some(p) if self.next_frame == NEVER => self.next_frame = self.tick.saturating_add(p),
            Some(_) => {}
            None => self.next_frame = NEVER,
        }
    }

    /// The frame at `self.tick`: every streaming port gets one.
    fn frame(&mut self, mem: &Mem, image: Option<&Image>) {
        let pts = self.tick.saturating_mul(1_000_000) / self.clock_hz.max(1);
        let mut work = Vec::new();
        for svc in &mut self.services {
            let mut out = Vec::new();
            svc.mmal.frame(image, pts, &mut out);
            if !out.is_empty() {
                work.push((svc.vc_port, svc.arm_port, out));
            }
        }
        for (vc, arm, out) in work {
            self.deliver(mem, vc, arm, out);
        }
        self.frames += 1;
        self.next_frame = NEVER;
        self.reschedule();
        self.flush(mem);
    }

    fn save<W: Sink + ?Sized>(&self, w: &mut W) -> Result<()> {
        w.write_u64(self.base)?;
        w.write_u32(self.vc_tx)?;
        w.write_u32(self.arm_rx)?;
        w.write_u32(self.next_port)?;
        w.write_u64(self.tick)?;
        w.write_u64(self.next_frame)?;
        w.write_u64(self.frames)?;
        w.write_u32(self.services.len() as u32)?;
        for s in &self.services {
            w.write_u32(s.fourcc)?;
            w.write_u32(s.vc_port)?;
            w.write_u32(s.arm_port)?;
            s.mmal.save(w)?;
            w.write_u32(s.tx_bulks.len() as u32)?;
            for b in &s.tx_bulks {
                w.write_bytes(b)?;
            }
            w.write_u32(s.rx_wanted.len() as u32)?;
            for (list, size) in &s.rx_wanted {
                w.write_u32(*list)?;
                w.write_u32(*size)?;
            }
        }
        w.write_u32(self.outq.len() as u32)?;
        for o in &self.outq {
            w.write_u32(o.msgid)?;
            w.write_bytes(&o.body)?;
        }
        Ok(())
    }

    fn load<'a, R: Source<'a> + ?Sized>(r: &mut R, clock_hz: u64) -> Result<Core> {
        let bad =
            |what: &str| Error::State(alloc::format!("bcm2835.vchiq: a saved {what} out of range"));
        let mut c = Core::new(clock_hz);
        c.base = r.read_u64()?;
        c.vc_tx = r.read_u32()?;
        c.arm_rx = r.read_u32()?;
        c.next_port = r.read_u32()?;
        c.tick = r.read_u64()?;
        c.next_frame = r.read_u64()?;
        c.frames = r.read_u64()?;
        let n = r.read_u32()?;
        if n > 0xfff {
            return Err(bad("service count"));
        }
        for _ in 0..n {
            let fourcc = r.read_u32()?;
            let kind = ServiceKind::of(fourcc).ok_or_else(|| bad("service"))?;
            let vc_port = r.read_u32()?;
            let arm_port = r.read_u32()?;
            let mmal = mmal::Mmal::load(r)?;
            let mut tx_bulks = VecDeque::new();
            for _ in 0..r.read_u32()?.min(1024) {
                tx_bulks.push_back(r.read_bytes()?.to_vec());
            }
            let mut rx_wanted = VecDeque::new();
            for _ in 0..r.read_u32()?.min(1024) {
                rx_wanted.push_back((r.read_u32()?, r.read_u32()?));
            }
            c.services.push(Service {
                fourcc,
                vc_port,
                arm_port,
                kind,
                mmal,
                tx_bulks,
                rx_wanted,
            });
        }
        for _ in 0..r.read_u32()?.min(1 << 16) {
            let id = r.read_u32()?;
            c.outq.push_back(Out {
                msgid: id,
                body: r.read_bytes()?.to_vec(),
            });
        }
        Ok(c)
    }
}

/// The VideoCore end, shared between the device, its doorbell window and
/// the mailbox that hands it the slot memory.
pub struct VideoCore {
    /// [`LockRank::DEVICE`]: everything the protocol knows.
    core: Mutex<Core>,
    /// The ARM's doorbell, as [`BELL0`] reads it.
    bell0: Mutex<u32>,
    bus: Mutex<Option<Weak<AddressSpace>>>,
    irq: Mutex<Option<WireSource>>,
    lazy: Mutex<Option<LazyHandle>>,
    /// What is in front of the camera.
    scene: Arc<Scene>,
    /// The device's tick and its next frame's, published for the scheduler.
    tick: AtomicU64,
    next: AtomicU64,
}

impl fmt::Debug for VideoCore {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("VideoCore")
            .field("tick", &self.tick.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl VideoCore {
    fn mem(&self) -> Option<Mem> {
        self.bus
            .lock()
            .as_ref()
            .and_then(Weak::upgrade)
            .map(|space| Mem { space })
    }

    /// Ring the ARM's doorbell, outside every lock of ours.
    fn after(&self, ring: bool) {
        if ring {
            *self.bell0.lock() |= BELL0_RUNG;
            let irq = self.irq.lock().clone();
            if let Some(irq) = irq {
                irq.set(Level::High);
            }
        }
    }

    fn publish(&self, c: &Core) {
        self.tick.store(c.tick, Ordering::Relaxed);
        self.next.store(c.next_frame, Ordering::Relaxed);
    }

    /// The VCHIQ hand-off: the ARM's slot memory, by bus address, from the
    /// mailbox's property tag. Zero if the VideoCore took it.
    pub fn handoff(&self, bus: u32) -> u32 {
        let Some(mem) = self.mem() else { return 1 };
        let mut c = self.core.lock();
        let status = c.init(&mem, u64::from(bus));
        self.publish(&c);
        status
    }

    /// The ARM rang: read what it posted.
    fn poll(&self) {
        let Some(mem) = self.mem() else { return };
        let ring = {
            let mut c = self.core.lock();
            c.poll(&mem);
            self.publish(&c);
            core::mem::take(&mut c.ring)
        };
        self.after(ring);
    }

    fn advance_to(&self, tick: u64) {
        let mem = self.mem();
        let image = self.scene.image();
        let ring = {
            let mut c = self.core.lock();
            if let Some(mem) = &mem {
                while c.next_frame <= tick {
                    let at = c.next_frame;
                    c.tick = at;
                    c.frame(mem, image.as_deref());
                }
            }
            c.tick = c.tick.max(tick);
            self.publish(&c);
            core::mem::take(&mut c.ring)
        };
        self.after(ring);
    }

    fn sync(&self, attrs: MemAttrs) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            let kind = if attrs.debug {
                AccessKind::Debug
            } else {
                AccessKind::Guest
            };
            let _ = handle.sync(kind);
        }
    }
}

struct Regs(Arc<VideoCore>);

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Regs")
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        self.0.sync(attrs);
        let v = if offset & !3 == BELL0 {
            let mut b = self.0.bell0.lock();
            let v = *b;
            if !attrs.debug && v != 0 {
                // Reading the doorbell answers it.
                *b = 0;
                drop(b);
                let irq = self.0.irq.lock().clone();
                if let Some(irq) = irq {
                    irq.set(Level::Low);
                }
            }
            v
        } else {
            0
        };
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // Ringing the VideoCore cannot be made harmless.
            return Err(BusError::BadAccess);
        }
        self.0.sync(attrs);
        if offset & !3 == BELL2 {
            self.0.poll();
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// The VideoCore's end of VCHIQ, and the MMAL camera behind it.
#[derive(Debug)]
pub struct Vchiq {
    shared: Arc<VideoCore>,
    region: RegionRef,
}

impl Vchiq {
    /// Validate `props` and build the device. See [`CLASS`].
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or ill-typed property,
    /// [`Error::Config`] if the scene's name is taken by another kind of host
    /// object.
    pub fn new(props: &Props) -> Result<Vchiq> {
        let mut r = props.reader();
        let scene_name = String::from(r.or_str("scene", DEFAULT_SCENE)?);
        let clock_hz = r.or_range("clock-hz", 1_000_000u64, 1_000..=1_000_000_000)?;
        r.finish()?;
        let scene = scene::attach(props, &scene_name)?;
        let shared = Arc::new(VideoCore {
            core: Mutex::with_rank(LockRank::DEVICE, Core::new(clock_hz)),
            bell0: Mutex::with_rank(LockRank::LEAF, 0),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            irq: Mutex::with_rank(LockRank::LEAF, None),
            lazy: Mutex::with_rank(LockRank::LEAF, None),
            scene,
            tick: AtomicU64::new(0),
            next: AtomicU64::new(NEVER),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::new(Regs(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        Ok(Vchiq { shared, region })
    }

    /// Give it the space the slot memory lives in, as `bind` does.
    pub fn attach_space(&self, space: &Arc<AddressSpace>) {
        *self.shared.bus.lock() = Some(Arc::downgrade(space));
    }

    /// The VideoCore end the mailbox's hand-off tag reaches.
    #[must_use]
    pub fn videocore(&self) -> &Arc<VideoCore> {
        &self.shared
    }

    /// Whether the ARM's doorbell is rung.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        *self.shared.bell0.lock() != 0
    }

    /// How many camera frames have been delivered to the ARM.
    #[must_use]
    pub fn frames(&self) -> u64 {
        self.shared.core.lock().frames
    }
}

/// The `bcm2835.vchiq` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 VCHIQ, the VideoCore's end: the slot protocol, and an MMAL camera fed from a host scene (a high-level boundary)",
    properties: &[
        PropertySpec {
            name: "scene",
            kind: ValueKind::Str,
            required: false,
            summary: "the host scene in front of the camera (default \"camera\")",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the rate of the device's clock, which frames are timed in (default 1 MHz)",
        },
    ],
    construct: |props| Ok(Box::new(Vchiq::new(props)?)),
};

impl Device for Vchiq {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The doorbell idles low and a fresh net already is; the space
        // arrives in `Instance::bind`.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut c = self.shared.core.lock();
            let tick = c.tick;
            *c = Core::new(c.clock_hz);
            c.tick = tick;
            self.shared.publish(&c);
        }
        *self.shared.bell0.lock() = 0;
        let irq = self.shared.irq.lock().clone();
        if let Some(irq) = irq {
            irq.set(Level::Low);
        }
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: String::from(port),
                message: String::from("VCHIQ drives one pin, `irq`: the ARM's doorbell 0"),
            });
        }
        *self.shared.irq.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        let rung = *self.shared.bell0.lock() != 0;
        let irq = self.shared.irq.lock().clone();
        if let Some(irq) = irq {
            irq.set(Level::from_bool(rung));
        }
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == VCHIQ_PORT)
            .then(|| Export::Opaque(Arc::clone(&self.shared) as Arc<dyn Any + Send + Sync>))
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u32(*self.shared.bell0.lock())?;
        self.shared.core.lock().save(w)?;
        match self.shared.scene.image() {
            Some(image) => {
                w.write_bool(true)?;
                w.write_bytes(&image.encode())
            }
            None => w.write_bool(false),
        }
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let bell0 = r.read_u32()?;
        let clock_hz = self.shared.core.lock().clock_hz;
        let core = Core::load(r, clock_hz)?;
        let image = if r.read_bool()? {
            Some(Arc::new(Image::decode(r.read_bytes()?)?))
        } else {
            None
        };
        {
            let mut c = self.shared.core.lock();
            *c = core;
            self.shared.publish(&c);
        }
        *self.shared.bell0.lock() = bell0;
        self.shared.scene.set(image);
        Ok(())
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        let next = self.shared.next.load(Ordering::Relaxed);
        (next != NEVER).then_some(next)
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.shared.lazy.lock() = Some(handle);
    }
}

impl Instance for Vchiq {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "the VideoCore reads and writes the slot memory and the camera's buffers, and \
                 needs that address space (`space = mem`)",
            ),
        })?;
        self.attach_space(space);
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Vchiq::new(props)?)))
}

/// What the validator should know about `bcm2835.vchiq`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("scene", ValueKind::Str))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1_000, 1_000_000_000))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests;
