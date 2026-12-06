//! The MMAL worker: components, ports, parameters and buffers.
//!
//! What the VideoCore's MMAL service answers, message by message, with the
//! structures of the Raspberry Pi `userland` headers
//! (`interface/mmal/vc/mmal_vc_msgs.h`, `interface/mmal/mmal_*.h`; BSD
//! 3-clause, Copyright (c) 2012 Broadcom Europe Ltd — the notice is in
//! `docs/platforms/raspi0.md`) laid out as a 32-bit ARM client lays them out:
//! pointers are four bytes, and the buffer header's 64-bit timestamps put it
//! on an 8-byte boundary. Every reply echoes the request's 24-byte header —
//! magic, message id, the client's control-service and waiter words — with
//! the status after it, which is how the client matches it to its request.
//!
//! The components are the ones a camera client creates (picamera 1.13's and
//! the kernel V4L2 driver's choice, observed): see `docs/platforms/raspi0.md`
//! for what each does here.

use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::error::{Error, Result};
use crate::core::state::{Sink, Source};
use crate::dev::camera::{Image, chroma_b, chroma_r, luma};

pub(super) const W_GET_VERSION: u32 = 3;
pub(super) const W_COMPONENT_CREATE: u32 = 4;
pub(super) const W_COMPONENT_DESTROY: u32 = 5;
pub(super) const W_COMPONENT_ENABLE: u32 = 6;
pub(super) const W_COMPONENT_DISABLE: u32 = 7;
pub(super) const W_PORT_INFO_GET: u32 = 8;
pub(super) const W_PORT_INFO_SET: u32 = 9;
pub(super) const W_PORT_ACTION: u32 = 10;
pub(super) const W_BUFFER_FROM_HOST: u32 = 11;
pub(super) const W_BUFFER_TO_HOST: u32 = 12;
pub(super) const W_PORT_PARAMETER_SET: u32 = 14;
pub(super) const W_PORT_PARAMETER_GET: u32 = 15;

pub(super) const S_SUCCESS: u32 = 0;
pub(super) const S_ENOSPC: u32 = 2;
pub(super) const S_EINVAL: u32 = 3;
pub(super) const S_ENOSYS: u32 = 4;
pub(super) const S_ENOENT: u32 = 5;

const A_ENABLE: u32 = 1;
const A_DISABLE: u32 = 2;
const A_FLUSH: u32 = 3;
const A_CONNECT: u32 = 4;
const A_DISCONNECT: u32 = 5;

const HDR: usize = 24;
const PORT_INFO_LEN: usize = 316;

pub(super) const P_SUPPORTED_ENCODINGS: u32 = 0x0001;
pub(super) const P_ZERO_COPY: u32 = 0x0004;
pub(super) const P_CAPTURE: u32 = 0x10011;
pub(super) const P_CAMERA_CONFIG: u32 = 0x10015;
pub(super) const P_CAMERA_INFO: u32 = 0x1001c;
pub(super) const P_CAMERA_SETTINGS: u32 = 0x10045;
pub(super) const P_FPS_RANGE: u32 = 0x1003e;
pub(super) const P_JPEG_Q_FACTOR: u32 = 0x10019;

fn le(b: &[u8], at: usize) -> u32 {
    b.get(at..at + 4)
        .map_or(0, |x| u32::from_le_bytes([x[0], x[1], x[2], x[3]]))
}
fn put(b: &mut Vec<u8>, v: u32) {
    b.extend_from_slice(&v.to_le_bytes());
}
fn set(b: &mut [u8], at: usize, v: u32) {
    if let Some(x) = b.get_mut(at..at + 4) {
        x.copy_from_slice(&v.to_le_bytes());
    }
}

pub(super) const fn enc(s: &[u8; 4]) -> u32 {
    u32::from_le_bytes(*s)
}
pub(super) const ENC_I420: u32 = enc(b"I420");
pub(super) const ENC_OPAQUE: u32 = enc(b"OPQV");
pub(super) const ENC_RGB24: u32 = enc(b"RGB3");
pub(super) const ENC_BGR24: u32 = enc(b"BGR3");
pub(super) const ENC_RGBA: u32 = enc(b"RGBA");
pub(super) const ENC_BGRA: u32 = enc(b"BGRA");
pub(super) const ENC_JPEG: u32 = enc(b"JPEG");

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum PortType {
    Control = 1,
    Input = 2,
    Output = 3,
}

#[derive(Debug, Clone)]
pub(super) struct Port {
    pub(super) ty: PortType,
    pub(super) index: u32,
    pub(super) index_all: u32,
    pub(super) enabled: bool,
    pub(super) encoding: u32,
    pub(super) variant: u32,
    pub(super) width: u32,
    pub(super) height: u32,
    pub(super) crop: [u32; 4],
    pub(super) frame_rate: [u32; 2],
    pub(super) par: [u32; 2],
    pub(super) color_space: u32,
    pub(super) bitrate: u32,
    pub(super) fmt_flags: u32,
    pub(super) buffer_num: u32,
    pub(super) buffer_size: u32,
    pub(super) params: Vec<(u32, Vec<u8>)>,
    /// Where a tunnelled output goes: (component handle, port index_all).
    pub(super) connected: Option<(u32, u32)>,
    /// Buffers the host has handed this port: the whole message, kept so
    /// the reply echoes its driver area.
    pub(super) buffers: Vec<Vec<u8>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Kind {
    CameraInfo,
    Camera,
    Splitter,
    Resize,
    ImageEncode,
    VideoEncode,
    Sink,
}

#[derive(Debug, Clone)]
pub(super) struct Component {
    pub(super) handle: u32,
    pub(super) kind: Kind,
    pub(super) name: String,
    pub(super) enabled: bool,
    pub(super) ports: Vec<Port>,
}

/// One message for the host, and the bulk payload that follows it, if any.
#[derive(Debug)]
pub(super) struct Reply {
    pub(super) msg: Vec<u8>,
    pub(super) bulk: Option<Vec<u8>>,
}

#[derive(Debug, Default)]
pub(super) struct Mmal {
    pub(super) components: Vec<Component>,
    pub(super) next_handle: u32,
}

fn new_port(ty: PortType, index: u32, index_all: u32, encoding: u32) -> Port {
    let video = ty != PortType::Control;
    Port {
        ty,
        index,
        index_all,
        enabled: false,
        encoding,
        variant: 0,
        width: if video { 1920 } else { 0 },
        height: if video { 1088 } else { 0 },
        crop: if video { [0, 0, 1920, 1080] } else { [0; 4] },
        frame_rate: if video { [30, 1] } else { [0, 0] },
        par: if video { [1, 1] } else { [0, 0] },
        color_space: 0,
        bitrate: 0,
        fmt_flags: 0,
        buffer_num: 0,
        buffer_size: 0,
        params: Vec::new(),
        connected: None,
        buffers: Vec::new(),
    }
}

fn reply_header(body: &[u8]) -> Vec<u8> {
    let mut r = body[..HDR.min(body.len())].to_vec();
    r.resize(HDR, 0);
    r
}

impl Mmal {
    pub(super) fn new() -> Mmal {
        Mmal {
            components: Vec::new(),
            next_handle: 0,
        }
    }

    fn comp(&mut self, h: u32) -> Option<&mut Component> {
        self.components.iter_mut().find(|c| c.handle == h)
    }

    fn port_by_handle(&mut self, h: u32, ph: u32) -> Option<&mut Port> {
        self.comp(h)?.ports.iter_mut().find(|p| p.index_all == ph)
    }

    pub(super) fn data(&mut self, body: &[u8], out: &mut Vec<Reply>) {
        let msgid = le(body, 4);
        let mut r = reply_header(body);
        match msgid {
            W_GET_VERSION => {
                for v in [0, 15, 1, 10] {
                    put(&mut r, v);
                }
            }
            W_COMPONENT_CREATE => {
                let name: Vec<u8> = body
                    .get(HDR + 4..(HDR + 4 + 128).min(body.len()))
                    .unwrap_or(&[])
                    .iter()
                    .copied()
                    .take_while(|&c| c != 0)
                    .collect();
                let name = String::from_utf8_lossy(&name).into_owned();
                let kind = match name.as_str() {
                    "camera_info" => Some((Kind::CameraInfo, 0, 0)),
                    "ril.camera" => Some((Kind::Camera, 0, 3)),
                    "ril.video_splitter" => Some((Kind::Splitter, 1, 4)),
                    "ril.resize" | "ril.isp" => Some((Kind::Resize, 1, 1)),
                    "ril.image_encode" => Some((Kind::ImageEncode, 1, 1)),
                    "ril.video_encode" => Some((Kind::VideoEncode, 1, 1)),
                    "ril.video_render" | "null_sink" => Some((Kind::Sink, 1, 0)),
                    _ => None,
                };
                match kind {
                    None => {
                        for v in [S_ENOSYS, 0, 0, 0, 0] {
                            put(&mut r, v);
                        }
                    }
                    Some((kind, ins, outs)) => {
                        // libmmal checks a handle has the shape of a VCOS
                        // block-pool handle — a block index plus one above
                        // three sub-pool bits, the index below 256
                        // (`vcos_generic_blockpool.h`) — and refuses to send
                        // a buffer to one that has not.
                        let handle = ((self.next_handle % 255) + 1) << 3;
                        self.next_handle = self.next_handle.wrapping_add(1);
                        let mut ports = vec![new_port(PortType::Control, 0, 0, 0)];
                        for i in 0..ins {
                            ports.push(new_port(PortType::Input, i, 1 + i, ENC_OPAQUE));
                        }
                        for i in 0..outs {
                            let e = match kind {
                                Kind::ImageEncode => ENC_JPEG,
                                Kind::Camera | Kind::Splitter => ENC_OPAQUE,
                                _ => ENC_I420,
                            };
                            ports.push(new_port(PortType::Output, i, 1 + ins + i, e));
                        }
                        self.components.push(Component {
                            handle,
                            kind,
                            name,
                            enabled: false,
                            ports,
                        });
                        for v in [S_SUCCESS, handle, ins, outs, 0] {
                            put(&mut r, v);
                        }
                    }
                }
            }
            W_COMPONENT_DESTROY | W_COMPONENT_ENABLE | W_COMPONENT_DISABLE => {
                let h = le(body, HDR);
                let st = match self.components.iter().position(|c| c.handle == h) {
                    Some(i) => {
                        match msgid {
                            W_COMPONENT_DESTROY => {
                                self.components.remove(i);
                            }
                            W_COMPONENT_ENABLE => self.components[i].enabled = true,
                            _ => self.components[i].enabled = false,
                        }
                        S_SUCCESS
                    }
                    None => S_ENOENT,
                };
                put(&mut r, st);
            }
            W_PORT_INFO_GET => {
                let (h, ty, idx) = (le(body, HDR), le(body, HDR + 4), le(body, HDR + 8));
                let port = self
                    .comp(h)
                    .and_then(|c| c.ports.iter().find(|p| p.ty as u32 == ty && p.index == idx))
                    .cloned();
                r = port_info(body, h, ty, idx, port.as_ref(), S_SUCCESS);
            }
            W_PORT_INFO_SET => {
                let (h, ty, idx) = (le(body, HDR), le(body, HDR + 4), le(body, HDR + 8));
                // port at 36 (64 bytes), format at 100 (32), es at 132 (44)
                let kind = self.comp(h).map(|c| c.kind);
                let mut status = S_ENOENT;
                let mut copy = None;
                if let Some(p) = self.comp(h).and_then(|c| {
                    c.ports
                        .iter_mut()
                        .find(|p| p.ty as u32 == ty && p.index == idx)
                }) {
                    let encoding = le(body, 104);
                    if p.ty == PortType::Control || supported(kind, p.ty, encoding) {
                        p.buffer_num = le(body, 36 + 44);
                        p.buffer_size = le(body, 36 + 48);
                        p.encoding = encoding;
                        p.variant = le(body, 108);
                        p.bitrate = le(body, 116);
                        p.fmt_flags = le(body, 120);
                        p.width = le(body, 132);
                        p.height = le(body, 136);
                        p.crop = [le(body, 140), le(body, 144), le(body, 148), le(body, 152)];
                        p.frame_rate = [le(body, 156), le(body, 160)];
                        p.par = [le(body, 164), le(body, 168)];
                        p.color_space = le(body, 172);
                        status = S_SUCCESS;
                    } else {
                        status = S_EINVAL;
                    }
                    copy = Some(p.clone());
                }
                // An input's new format carries on to the outputs that
                // follow it, as a connection's does.
                if let Some(p) = copy
                    .as_ref()
                    .filter(|p| status == S_SUCCESS && p.ty == PortType::Input)
                {
                    self.propagate(p, h, p.index_all);
                }
                r = port_info(body, h, ty, idx, copy.as_ref(), status);
            }
            W_PORT_ACTION => {
                let (h, ph, action) = (le(body, HDR), le(body, HDR + 4), le(body, HDR + 8));
                let mut st = S_SUCCESS;
                let mut returned = Vec::new();
                match action {
                    A_ENABLE => match self.port_by_handle(h, ph) {
                        Some(p) => {
                            p.enabled = true;
                            let (n, s) = (le(body, HDR + 12 + 44), le(body, HDR + 12 + 48));
                            if n != 0 {
                                p.buffer_num = n;
                                p.buffer_size = s;
                            }
                        }
                        None => st = S_ENOENT,
                    },
                    A_DISABLE | A_FLUSH => match self.port_by_handle(h, ph) {
                        Some(p) => {
                            if action == A_DISABLE {
                                p.enabled = false;
                            }
                            returned = core::mem::take(&mut p.buffers);
                        }
                        None => st = S_ENOENT,
                    },
                    A_CONNECT => {
                        let (h2, ph2) = (le(body, HDR + 12), le(body, HDR + 16));
                        match self.port_by_handle(h, ph) {
                            Some(p) => {
                                p.connected = Some((h2, ph2));
                                let from = p.clone();
                                self.propagate(&from, h2, ph2);
                            }
                            None => st = S_ENOENT,
                        }
                    }
                    A_DISCONNECT => match self.port_by_handle(h, ph) {
                        Some(p) => p.connected = None,
                        None => st = S_ENOENT,
                    },
                    _ => {}
                }
                put(&mut r, st);
                out.push(Reply { msg: r, bulk: None });
                // Buffers a disable or flush hands back, empty.
                for mut b in returned {
                    to_host(&mut b);
                    set(&mut b, 76, 0);
                    set(&mut b, 80, 0);
                    set(&mut b, 160, 0);
                    out.push(Reply { msg: b, bulk: None });
                }
                return;
            }
            W_PORT_PARAMETER_SET => {
                let (h, ph) = (le(body, HDR), le(body, HDR + 4));
                let id = le(body, HDR + 8);
                let size = (le(body, HDR + 12) as usize).min(body.len().saturating_sub(HDR + 8));
                let value = body[HDR + 8..HDR + 8 + size].to_vec();
                let st = match self.port_by_handle(h, ph) {
                    Some(p) => {
                        p.params.retain(|(i, _)| *i != id);
                        p.params.push((id, value));
                        S_SUCCESS
                    }
                    None => S_ENOENT,
                };
                put(&mut r, st);
            }
            W_PORT_PARAMETER_GET => {
                let (h, ph) = (le(body, HDR), le(body, HDR + 4));
                let id = le(body, HDR + 8);
                let size = le(body, HDR + 12) as usize;
                let kind = self.comp(h).map(|c| c.kind);
                let stored = self.port_by_handle(h, ph).and_then(|p| {
                    p.params
                        .iter()
                        .find(|(i, _)| *i == id)
                        .map(|(_, v)| v.clone())
                });
                let value = stored.or_else(|| default_param(kind, id, size));
                match value {
                    Some(mut v) if v.len() <= size => {
                        let n = v.len() as u32;
                        set(&mut v, 4, n);
                        put(&mut r, S_SUCCESS);
                        r.extend_from_slice(&v);
                    }
                    Some(v) => {
                        put(&mut r, S_ENOSPC);
                        put(&mut r, id);
                        put(&mut r, v.len() as u32);
                    }
                    None => {
                        put(&mut r, S_ENOSYS);
                        put(&mut r, id);
                        put(&mut r, size as u32);
                    }
                }
            }
            W_BUFFER_FROM_HOST => {
                let (h, ph) = (le(body, 28), le(body, 32));
                match self.port_by_handle(h, ph) {
                    Some(p) if p.enabled => p.buffers.push(body.to_vec()),
                    _ => {
                        let mut b = body.to_vec();
                        to_host(&mut b);
                        set(&mut b, 76, 0);
                        out.push(Reply { msg: b, bulk: None });
                    }
                }
                return;
            }
            // Statistics, the opaque allocator, DRM, host logs and the rest:
            // not implemented, and said so.
            _ => put(&mut r, S_ENOSYS),
        }
        out.push(Reply { msg: r, bulk: None });
    }

    /// A connection carries the source's format to the input it feeds, and a
    /// splitter or resizer starts its outputs at its input's format, which is
    /// what a client reads back before it picks an output format of its own.
    fn propagate(&mut self, from: &Port, h: u32, input: u32) {
        let Some(c) = self.comp(h) else { return };
        let copies_out = matches!(c.kind, Kind::Splitter | Kind::Resize);
        for p in &mut c.ports {
            if p.index_all == input || (copies_out && p.ty == PortType::Output) {
                p.encoding = from.encoding;
                p.variant = from.variant;
                p.width = from.width;
                p.height = from.height;
                p.crop = from.crop;
                p.frame_rate = from.frame_rate;
                p.par = from.par;
                p.color_space = from.color_space;
            }
        }
    }

    /// Whether a camera output is producing frames now: enabled, on an
    /// enabled camera, and for the video and still ports capturing.
    fn producing(c: &Component, p: &Port) -> bool {
        c.kind == Kind::Camera
            && c.enabled
            && p.ty == PortType::Output
            && p.enabled
            && (p.index == 0
                || p.params
                    .iter()
                    .find(|(i, _)| *i == P_CAPTURE)
                    .is_some_and(|(_, v)| le(v, 8) != 0))
    }

    /// The frame rate of the first camera port producing frames, as a
    /// fraction, or `None` if none is.
    pub(super) fn streaming_rate(&self) -> Option<[u32; 2]> {
        self.components.iter().find_map(|c| {
            c.ports
                .iter()
                .find(|p| Self::producing(c, p))
                .map(|p| match p.frame_rate {
                    [0, _] | [_, 0] => [30, 1],
                    r => r,
                })
        })
    }

    /// One frame on each capturing camera output with a buffer waiting.
    pub(super) fn frame(&mut self, image: Option<&Image>, pts: u64, out: &mut Vec<Reply>) {
        let mut work = Vec::new();
        for c in &self.components {
            for p in &c.ports {
                if Self::producing(c, p) {
                    work.push((c.handle, p.clone()));
                }
            }
        }
        for (h, port) in work {
            self.deliver(h, &port, image, pts, out, 0);
            if port.index == 2 {
                // A still is one frame.
                if let Some(p) = self.port_by_handle(h, port.index_all) {
                    p.params.retain(|(i, _)| *i != P_CAPTURE);
                }
            }
        }
    }

    fn deliver(
        &mut self,
        h: u32,
        port: &Port,
        image: Option<&Image>,
        pts: u64,
        out: &mut Vec<Reply>,
        depth: u32,
    ) {
        if depth > 4 {
            return;
        }
        if let Some((h2, p2)) = port.connected {
            let Some(c) = self.components.iter().find(|c| c.handle == h2) else {
                return;
            };
            // A tunnelled component works on what its enabled ports carry:
            // picamera never enables the splitter as a component, only its
            // ports, and the firmware passes frames through it regardless.
            let kind = c.kind;
            let outs: Vec<Port> = c
                .ports
                .iter()
                .filter(|p| p.ty == PortType::Output && p.enabled)
                .cloned()
                .collect();
            let _ = p2;
            match kind {
                Kind::Splitter | Kind::Resize | Kind::ImageEncode => {
                    for o in outs {
                        self.deliver(h2, &o, image, pts, out, depth + 1);
                    }
                }
                _ => {}
            }
            return;
        }
        // To the host, if it left a buffer.
        let Some(p) = self.port_by_handle(h, port.index_all) else {
            return;
        };
        if p.buffers.is_empty() {
            return;
        }
        let mut b = p.buffers.remove(0);
        let alloc = le(&b, 72) as usize;
        let data = render(image, port);
        let len = data.len().min(alloc);
        to_host(&mut b);
        set(&mut b, 76, len as u32);
        set(&mut b, 80, 0);
        // FRAME_END | KEYFRAME
        set(&mut b, 84, (1 << 2) | (1 << 3));
        set(&mut b, 88, pts as u32);
        set(&mut b, 92, (pts >> 32) as u32);
        set(&mut b, 96, pts as u32);
        set(&mut b, 100, (pts >> 32) as u32);
        set(&mut b, 152, 0);
        if len <= 128 {
            set(&mut b, 160, len as u32);
            if b.len() >= 164 + len {
                b[164..164 + len].copy_from_slice(&data[..len]);
            }
            out.push(Reply { msg: b, bulk: None });
        } else {
            set(&mut b, 160, 0);
            let mut payload = data;
            payload.truncate(len);
            payload.resize((len + 3) & !3, 0);
            out.push(Reply {
                msg: b,
                bulk: Some(payload),
            });
        }
    }
}

/// Turn a kept `BUFFER_FROM_HOST` into its `BUFFER_TO_HOST`: the id, and the
/// words the host leaves uninitialised that the reply must not echo — no
/// referenced buffer (its driver area and `has_reference`), not zero copy.
fn to_host(b: &mut [u8]) {
    set(b, 4, W_BUFFER_TO_HOST);
    if let Some(r) = b.get_mut(40..56) {
        r.fill(0);
    }
    set(b, 152, 0);
    set(b, 156, 0);
}

fn supported(kind: Option<Kind>, ty: PortType, e: u32) -> bool {
    let raw = [
        ENC_I420, ENC_RGB24, ENC_BGR24, ENC_RGBA, ENC_BGRA, ENC_OPAQUE,
    ];
    match (kind, ty) {
        (Some(Kind::ImageEncode), PortType::Output) => e == ENC_JPEG,
        (Some(Kind::VideoEncode), PortType::Output) => true,
        _ => raw.contains(&e),
    }
}

fn default_param(kind: Option<Kind>, id: u32, size: usize) -> Option<Vec<u8>> {
    let mut v = Vec::new();
    put(&mut v, id);
    put(&mut v, 0);
    match id {
        P_CAMERA_INFO if kind == Some(Kind::CameraInfo) => {
            if size < 152 {
                return None;
            }
            put(&mut v, 1); // cameras
            put(&mut v, 0); // flashes
            for i in 0..4 {
                if i == 0 {
                    for x in [0, 2592, 1944, 1] {
                        put(&mut v, x);
                    }
                    let mut name = [0u8; 16];
                    name[..6].copy_from_slice(b"ov5647");
                    v.extend_from_slice(&name);
                } else {
                    v.extend_from_slice(&[0u8; 32]);
                }
            }
            put(&mut v, 0);
            put(&mut v, 0);
        }
        P_CAMERA_CONFIG => {
            for x in [2592, 1944, 0, 1, 1920, 1080, 3, 0, 0, 1] {
                put(&mut v, x);
            }
        }
        P_CAMERA_SETTINGS => {
            for x in [33_000, 1, 1, 1, 1, 3, 2, 3, 2, 0] {
                put(&mut v, x);
            }
        }
        P_FPS_RANGE => {
            for x in [1, 1, 90, 1] {
                put(&mut v, x);
            }
        }
        P_SUPPORTED_ENCODINGS => {
            for x in [
                ENC_I420, ENC_RGB24, ENC_BGR24, ENC_RGBA, ENC_BGRA, ENC_OPAQUE,
            ] {
                put(&mut v, x);
            }
        }
        P_ZERO_COPY | P_CAPTURE => put(&mut v, 0),
        // Any other camera parameter a client reads before it has set one —
        // picamera probes the annotation structure's revision this way —
        // reads as zeros of the size asked for: the feature off, the
        // setting at its origin.
        _ if kind == Some(Kind::Camera) && id >> 16 == 1 && (8..=1024).contains(&size) => {
            v.resize(size, 0);
        }
        _ => return None,
    }
    Some(v)
}

fn port_info(body: &[u8], h: u32, ty: u32, idx: u32, port: Option<&Port>, status: u32) -> Vec<u8> {
    let mut r = reply_header(body);
    put(&mut r, if port.is_some() { status } else { S_ENOENT });
    put(&mut r, h);
    put(&mut r, ty);
    put(&mut r, idx);
    put(&mut r, u32::from(port.is_some()));
    let Some(p) = port else {
        r.resize(PORT_INFO_LEN, 0);
        return r;
    };
    put(&mut r, p.index_all);
    put(&mut r, 0); // priv
    put(&mut r, 0); // name
    put(&mut r, p.ty as u32);
    put(&mut r, p.index | (p.index_all << 16));
    put(&mut r, u32::from(p.enabled));
    put(&mut r, 0); // format
    let frame = frame_size(p);
    let (nmin, smin, nrec, srec) = match p.ty {
        PortType::Control => (0, 0, 0, 0),
        _ if p.encoding == ENC_OPAQUE => (1, 128, 3, 128),
        _ => (1, frame, 3, frame),
    };
    for v in [
        nmin,
        smin,
        0,
        nrec,
        srec,
        p.buffer_num.max(nmin),
        p.buffer_size.max(smin),
        0,
        0,
        0,
    ] {
        put(&mut r, v);
    }
    put(&mut r, if p.ty == PortType::Control { 1 } else { 3 });
    put(&mut r, p.encoding);
    put(&mut r, p.variant);
    put(&mut r, 0);
    put(&mut r, p.bitrate);
    put(&mut r, p.fmt_flags);
    put(&mut r, 0);
    put(&mut r, 0);
    put(&mut r, p.width);
    put(&mut r, p.height);
    for v in p.crop {
        put(&mut r, v);
    }
    for v in p.frame_rate {
        put(&mut r, v);
    }
    for v in p.par {
        put(&mut r, v);
    }
    put(&mut r, p.color_space);
    r.resize(PORT_INFO_LEN, 0);
    r
}

fn align(v: u32, a: u32) -> u32 {
    (v + a - 1) & !(a - 1)
}

/// The visible size and the buffer geometry of a raw frame on `p`.
fn geometry(p: &Port) -> (u32, u32, u32, u32) {
    let w = if p.crop[2] != 0 { p.crop[2] } else { p.width };
    let h = if p.crop[3] != 0 { p.crop[3] } else { p.height };
    match p.encoding {
        ENC_I420 => (w, h, align(w, 32), align(h, 16)),
        _ => (w, h, align(w, 16), align(h, 16)),
    }
}

pub(super) fn frame_size(p: &Port) -> u32 {
    let (_, _, pw, ph) = geometry(p);
    let px = pw * ph;
    match p.encoding {
        ENC_RGB24 | ENC_BGR24 => px * 3,
        ENC_RGBA | ENC_BGRA => px * 4,
        ENC_OPAQUE => 128,
        ENC_JPEG => px * 3,
        _ => px * 3 / 2,
    }
}

/// The scene as `p`'s encoding and size: nearest neighbour, the scene filling
/// the frame.
pub(super) fn render(image: Option<&Image>, p: &Port) -> Vec<u8> {
    let (w, h, pw, ph) = geometry(p);
    let at = |x: u32, y: u32| -> (u8, u8, u8) {
        match image {
            Some(img) if img.jpeg_bytes().is_none() && w > 0 && h > 0 => {
                let sx = (u64::from(x) * u64::from(img.width()) / u64::from(w)) as u32;
                let sy = (u64::from(y) * u64::from(img.height()) / u64::from(h)) as u32;
                img.rgb_at(sx.min(img.width() - 1), sy.min(img.height() - 1))
            }
            Some(_) => (128, 128, 128),
            None => (0, 0, 0),
        }
    };
    match p.encoding {
        // A JPEG scene goes through as it is, as the parallel sensors pass
        // one; anything else is encoded.
        ENC_JPEG => match image.and_then(Image::jpeg_bytes) {
            Some(bytes) => bytes.to_vec(),
            None => {
                let quality = p
                    .params
                    .iter()
                    .find(|(i, _)| *i == P_JPEG_Q_FACTOR)
                    .map_or(85, |(_, v)| le(v, 8));
                super::jpeg::encode(w, h, quality, at)
            }
        },
        ENC_RGB24 | ENC_BGR24 | ENC_RGBA | ENC_BGRA => {
            let bpp = if matches!(p.encoding, ENC_RGBA | ENC_BGRA) {
                4
            } else {
                3
            };
            let bgr = matches!(p.encoding, ENC_BGR24 | ENC_BGRA);
            let mut out = vec![0u8; (pw * ph * bpp) as usize];
            for y in 0..h.min(ph) {
                for x in 0..w.min(pw) {
                    let (r, g, b) = at(x, y);
                    let i = ((y * pw + x) * bpp) as usize;
                    let (a, c) = if bgr { (b, r) } else { (r, b) };
                    out[i] = a;
                    out[i + 1] = g;
                    out[i + 2] = c;
                    if bpp == 4 {
                        out[i + 3] = 0xff;
                    }
                }
            }
            out
        }
        _ => {
            // I420: Y plane, then U, then V, each chroma plane half-size.
            let mut out = vec![0u8; (pw * ph * 3 / 2) as usize];
            let (cw, ch) = (pw / 2, ph / 2);
            let ybase = 0usize;
            let ubase = (pw * ph) as usize;
            let vbase = ubase + (cw * ch) as usize;
            for y in 0..ph {
                for x in 0..pw {
                    let (r, g, b) = if x < w && y < h { at(x, y) } else { (0, 0, 0) };
                    out[ybase + (y * pw + x) as usize] = luma(r, g, b);
                    if x % 2 == 0 && y % 2 == 0 {
                        let i = ((y / 2) * cw + x / 2) as usize;
                        out[ubase + i] = chroma_b(r, g, b);
                        out[vbase + i] = chroma_r(r, g, b);
                    }
                }
            }
            out
        }
    }
}

// ---------------------------------------------------------------------------
// snapshot
// ---------------------------------------------------------------------------

fn bad(what: &str) -> Error {
    Error::State(alloc::format!(
        "bcm2835.vchiq: a saved MMAL {what} is out of range"
    ))
}

impl Mmal {
    /// Write the worker's whole state.
    pub(super) fn save<W: Sink + ?Sized>(&self, w: &mut W) -> Result<()> {
        w.write_u32(self.next_handle)?;
        w.write_u32(self.components.len() as u32)?;
        for c in &self.components {
            w.write_u32(c.handle)?;
            w.write_u8(c.kind as u8)?;
            w.write_str(&c.name)?;
            w.write_bool(c.enabled)?;
            w.write_u32(c.ports.len() as u32)?;
            for p in &c.ports {
                w.write_u8(p.ty as u8)?;
                for v in [
                    p.index,
                    p.index_all,
                    p.encoding,
                    p.variant,
                    p.width,
                    p.height,
                ] {
                    w.write_u32(v)?;
                }
                w.write_bool(p.enabled)?;
                for v in p.crop.iter().chain(&p.frame_rate).chain(&p.par) {
                    w.write_u32(*v)?;
                }
                for v in [
                    p.color_space,
                    p.bitrate,
                    p.fmt_flags,
                    p.buffer_num,
                    p.buffer_size,
                ] {
                    w.write_u32(v)?;
                }
                w.write_u32(p.params.len() as u32)?;
                for (id, v) in &p.params {
                    w.write_u32(*id)?;
                    w.write_bytes(v)?;
                }
                match p.connected {
                    Some((h, i)) => {
                        w.write_bool(true)?;
                        w.write_u32(h)?;
                        w.write_u32(i)?;
                    }
                    None => w.write_bool(false)?,
                }
                w.write_u32(p.buffers.len() as u32)?;
                for b in &p.buffers {
                    w.write_bytes(b)?;
                }
            }
        }
        Ok(())
    }

    /// The inverse of [`Mmal::save`].
    pub(super) fn load<'a, R: Source<'a> + ?Sized>(r: &mut R) -> Result<Mmal> {
        let next_handle = r.read_u32()?;
        let n = r.read_u32()?;
        if n > 256 {
            return Err(bad("component count"));
        }
        let mut components = Vec::new();
        for _ in 0..n {
            let handle = r.read_u32()?;
            let kind = match r.read_u8()? {
                0 => Kind::CameraInfo,
                1 => Kind::Camera,
                2 => Kind::Splitter,
                3 => Kind::Resize,
                4 => Kind::ImageEncode,
                5 => Kind::VideoEncode,
                6 => Kind::Sink,
                _ => return Err(bad("component kind")),
            };
            let name = String::from(r.read_str()?);
            let enabled = r.read_bool()?;
            let np = r.read_u32()?;
            if np > 16 {
                return Err(bad("port count"));
            }
            let mut ports = Vec::new();
            for _ in 0..np {
                let ty = match r.read_u8()? {
                    1 => PortType::Control,
                    2 => PortType::Input,
                    3 => PortType::Output,
                    _ => return Err(bad("port type")),
                };
                let mut p = new_port(ty, 0, 0, 0);
                p.index = r.read_u32()?;
                p.index_all = r.read_u32()?;
                p.encoding = r.read_u32()?;
                p.variant = r.read_u32()?;
                p.width = r.read_u32()?;
                p.height = r.read_u32()?;
                p.enabled = r.read_bool()?;
                for v in p
                    .crop
                    .iter_mut()
                    .chain(p.frame_rate.iter_mut())
                    .chain(p.par.iter_mut())
                {
                    *v = r.read_u32()?;
                }
                p.color_space = r.read_u32()?;
                p.bitrate = r.read_u32()?;
                p.fmt_flags = r.read_u32()?;
                p.buffer_num = r.read_u32()?;
                p.buffer_size = r.read_u32()?;
                let nparams = r.read_u32()?;
                if nparams > 1024 {
                    return Err(bad("parameter count"));
                }
                for _ in 0..nparams {
                    let id = r.read_u32()?;
                    p.params.push((id, r.read_bytes()?.to_vec()));
                }
                if r.read_bool()? {
                    p.connected = Some((r.read_u32()?, r.read_u32()?));
                }
                let nb = r.read_u32()?;
                if nb > 1024 {
                    return Err(bad("buffer count"));
                }
                for _ in 0..nb {
                    p.buffers.push(r.read_bytes()?.to_vec());
                }
                ports.push(p);
            }
            components.push(Component {
                handle,
                kind,
                name,
                enabled,
                ports,
            });
        }
        Ok(Mmal {
            components,
            next_handle,
        })
    }
}
