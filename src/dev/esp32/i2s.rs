//! The ESP32's I2S0/I2S1 (`0x3ff4f000` and `0x3ff6d000`, 4 KiB each) in
//! **camera mode**.
//!
//! ESP32 TRM v5.9 chapter 22 (I2S Controller) and §2.6 (I2S DMA Interface)
//! for what it does; `soc/i2s_reg.h` for every offset, bit and reset value.
//! Blockstream's Jade takes its QR codes through I2S0 this way.
//!
//! # Camera slave receiving mode (§22.5.2)
//!
//! With `I2S_CONF2.LCD_EN` and `I2S_CONF2.CAMERA_EN` set the block is a DVP
//! slave: the sensor's `PCLK` arrives on `I2SnI_WS_in`, its data on
//! `I2SnI_Data_in`, and "when I2Sn_H_SYNC, I2S_V_SYNC and I2S_H_REF are held
//! high" it latches one sample a `PCLK`. Frames come from a `camera.sensor`
//! through the DVP port named by the `sensor` property, on the timeline of
//! `camrx.rs`; this device's clock domain is the pixel clock:
//!
//! ```text
//!   object i2s0 "esp32.i2s" { clock = pclk, space = mem, sensor = "dvp0" }
//! ```
//!
//! What it models:
//!
//! * The timeline runs while camera mode is on. **`I2S_CONF.RX_START`**
//!   gates the capture: a line whose data ends while it is set is taken,
//!   whole. The sync inputs are taken to have been inverted through the GPIO
//!   matrix as the guest set them up (§22.5.2's "it will be inverted when
//!   routed"), so every active line is valid data.
//! * **The receive FIFO's packing** (§22.4.5, Table 22.4-3 and Figure
//!   22.4-6), each `PCLK` giving a 16-bit sample: with `I2S_RX_FIFO_MOD` 0 or
//!   1 (16-bit, the camera-mode setting) two samples make a 32-bit word, the
//!   earlier in bits 31:16 — a sample left over at a line's end waits for the
//!   next line — and with 2 or 3 (32-bit) a sample is a word of its own, in
//!   bits 15:0. The sample is the sensor's data shifted to the I2S data input
//!   its `D0` is routed to, the `data-shift` property (default 0): an 8-bit
//!   sensor routed to `I2SnI_Data_in[15:8]` is `data-shift = 8`.
//! * **The in-link DMA** (§2.3.2, §2.6), which this block masters itself
//!   (`space = mem`): `I2S_IN_LINK` (`ADDR` the low 20 bits of a descriptor
//!   in internal RAM, so the list is at `0x3ff00000 | ADDR`; `START`, `STOP`,
//!   `RESTART` self-clearing; `PARK`), the linked-list descriptors of
//!   `dmadesc.rs` with `I2S_LC_CONF.CHECK_OWNER`, `I2S_RXEOF_NUM`
//!   (an EOF every that many words, §2.6; 0 never), `I2S_IN_EOF_DES_ADDR`,
//!   `I2S_INLINK_DSCR`, `_BF0` and `_BF1`. `I2S_FIFO_CONF.DSCR_EN` clear
//!   means the CPU reads the FIFO, which is not modelled: the data is
//!   dropped.
//! * **The DMA interrupts** (§22.6.2): `IN_SUC_EOF`, `IN_DONE`,
//!   `IN_DSCR_EMPTY` and `IN_DSCR_ERR` in `I2S_INT_RAW`/`ST`/`ENA`/`CLR`, to
//!   one `irq` output: interrupt-matrix source 32 (I2S0) or 33 (I2S1).
//! * The resets: `I2S_LC_CONF.IN_RST`, `AHBM_RST` and `AHBM_FIFO_RST` put
//!   the in-link back to idle; `I2S_CONF.RX_RESET` and `RX_FIFO_RESET` drop a
//!   half-filled word and the EOF count.
//! * A **`vsync` output** carrying the sensor's `VSYNC` as it drives it
//!   (high in the blanking for an OmniVision-style part), while camera mode
//!   is on, and low otherwise — for a board that routes the pin to a GPIO
//!   as well, which is how a driver finds the frame start to set `RX_START`
//!   at.
//!
//! # Not modelled
//!
//! Audio I2S — the serial modes, clocks, PCM/PDM, the CVSD and PLC engines —
//! and the LCD master transmitting mode: registers stored with their reset
//! values, nothing sent or received. The **out-link** is registers only:
//! `OUTLINK_START` is accepted and nothing is fetched. The FIFOs themselves
//! (`I2S_FIFO_RD` reads 0, no `RX_WFULL`/`RX_TAKE_DATA`/`RX_HUNG`), and
//! timing beyond a line at a time: the DMA is instantaneous.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use super::camrx::{Due, Lazy, Timeline};
use super::dmadesc::{self, Rules, Walker, any_buffer, cause};
use super::{Block, OutPin, Window, merge};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::{AddressSpace, MemAttrs, MemOps, Region, RegionRef, RequesterId};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::WireSource;
use crate::dev::camera::dvp::{self, DvpPort};
use crate::machine::realize::{BindCtx, Instance};

/// The class name.
pub const CLASS_NAME: &str = "esp32.i2s";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

/// The registers decoded: `0x000`-`0x0fc`; the rest of the window reads 0.
const REGS: usize = 64;

/// The high bits of a link address: `I2S_INLINK_ADDR` holds the low 20 bits
/// of a descriptor in the ESP32's internal DRAM.
pub const LINK_BASE: u32 = 0x3ff0_0000;

/// `I2S_CONF_REG`.
pub const CONF: u32 = 0x08;
/// `I2S_INT_RAW_REG`.
pub const INT_RAW: u32 = 0x0c;
/// `I2S_INT_ST_REG`.
pub const INT_ST: u32 = 0x10;
/// `I2S_INT_ENA_REG`.
pub const INT_ENA: u32 = 0x14;
/// `I2S_INT_CLR_REG`.
pub const INT_CLR: u32 = 0x18;
/// `I2S_FIFO_CONF_REG`.
pub const FIFO_CONF: u32 = 0x20;
/// `I2S_RXEOF_NUM_REG`.
pub const RXEOF_NUM: u32 = 0x24;
/// `I2S_CONF_CHAN_REG`.
pub const CONF_CHAN: u32 = 0x2c;
/// `I2S_OUT_LINK_REG`.
pub const OUT_LINK: u32 = 0x30;
/// `I2S_IN_LINK_REG`.
pub const IN_LINK: u32 = 0x34;
/// `I2S_IN_EOF_DES_ADDR_REG`.
pub const IN_EOF_DES_ADDR: u32 = 0x3c;
/// `I2S_INLINK_DSCR_REG`.
pub const INLINK_DSCR: u32 = 0x48;
/// `I2S_INLINK_DSCR_BF0_REG`.
pub const INLINK_DSCR_BF0: u32 = 0x4c;
/// `I2S_INLINK_DSCR_BF1_REG`.
pub const INLINK_DSCR_BF1: u32 = 0x50;
/// `I2S_LC_CONF_REG`.
pub const LC_CONF: u32 = 0x60;
/// `I2S_CONF2_REG`.
pub const CONF2: u32 = 0xa8;
/// `I2S_STATE_REG`.
pub const STATE: u32 = 0xbc;
/// `I2S_DATE_REG`.
pub const DATE: u32 = 0xfc;

const FIFO_RD: u32 = 0x04;
const INFIFO_POP: u32 = 0x68;
const LC_STATE0: u32 = 0x6c;
const LC_STATE1: u32 = 0x70;

/// `I2S_CONF`: `RX_RESET`.
pub const RX_RESET: u32 = 1 << 1;
/// `I2S_CONF`: `RX_FIFO_RESET`.
pub const RX_FIFO_RESET: u32 = 1 << 3;
/// `I2S_CONF`: `RX_START`.
pub const RX_START: u32 = 1 << 5;
/// `I2S_FIFO_CONF`: `DSCR_EN`.
pub const DSCR_EN: u32 = 1 << 12;
/// `I2S_FIFO_CONF`: `RX_FIFO_MOD`'s shift (three bits).
pub const RX_FIFO_MOD_SHIFT: u32 = 16;
/// `I2S_LC_CONF`: `IN_RST`.
pub const IN_RST: u32 = 1 << 0;
const AHBM_FIFO_RST: u32 = 1 << 2;
const AHBM_RST: u32 = 1 << 3;
/// `I2S_LC_CONF`: `CHECK_OWNER`.
pub const CHECK_OWNER: u32 = 1 << 12;
/// `I2S_CONF2`: `CAMERA_EN`.
pub const CAMERA_EN: u32 = 1 << 0;
/// `I2S_CONF2`: `LCD_EN`.
pub const LCD_EN: u32 = 1 << 5;

const LINK_ADDR: u32 = 0x000f_ffff;
const LINK_STOP: u32 = 1 << 28;
const LINK_START: u32 = 1 << 29;
const LINK_RESTART: u32 = 1 << 30;
const LINK_PARK: u32 = 1 << 31;

/// `I2S_IN_DONE_INT`.
pub const IN_DONE: u32 = 1 << 8;
/// `I2S_IN_SUC_EOF_INT`.
pub const IN_SUC_EOF: u32 = 1 << 9;
/// `I2S_IN_DSCR_ERR_INT`.
pub const IN_DSCR_ERR: u32 = 1 << 13;
/// `I2S_IN_DSCR_EMPTY_INT`.
pub const IN_DSCR_EMPTY: u32 = 1 << 15;
const INT_MASK: u32 = 0x1_ffff;

/// The registers that do not reset to zero (`soc/i2s_reg.h`).
const RESET: &[(u32, u32)] = &[
    (CONF, 0x0003_0300),      // RX/TX_MSB_RIGHT, RX/TX_RIGHT_FIRST
    (FIFO_CONF, 0x0000_1820), // DSCR_EN, TX/RX_DATA_NUM 32
    (RXEOF_NUM, 64),
    (LC_CONF, 0x0000_0100), // OUT_EOF_MODE
    (0x074, 0x0000_0810),   // LC_HUNG_CONF
    (0x080, 0x8000_7fff),   // CVSD_CONF0
    (0x084, 0x000a_0500),   // CVSD_CONF1
    (0x088, 0x0005_02a4),   // CVSD_CONF2
    (0x08c, 0x08a8_0339),   // PLC_CONF0
    (0x090, 0xa017_8a05),   // PLC_CONF1
    (0x094, 0x0000_0028),   // PLC_CONF2
    (0x0a0, 0x0000_0089),   // CONF1
    (0x0a4, 0x0000_000a),   // PD_CONF
    (0x0ac, 0x0000_0004),   // CLKM_CONF
    (0x0b0, 0x0041_0186),   // SAMPLE_RATE_CONF
    (0x0b4, 0x0155_0020),   // PDM_CONF
    (0x0b8, 0x000f_01e0),   // PDM_FREQ_CONF
    (DATE, 0x0160_4201),
];

fn reset_words() -> [u32; REGS] {
    let mut w = [0u32; REGS];
    for &(off, v) in RESET {
        w[(off / 4) as usize] = v;
    }
    w
}

#[derive(Debug, Clone)]
struct State {
    words: [u32; REGS],
    tl: Timeline,
    /// The earlier sample of a 16-bit pair, waiting for the later.
    half: Option<u16>,
    /// Words since the last EOF, for `I2S_RXEOF_NUM`.
    rx_words: u32,
}

impl State {
    fn reset(ticks: u64) -> State {
        let mut tl = Timeline::new();
        tl.ticks = ticks;
        State {
            words: reset_words(),
            tl,
            half: None,
            rx_words: 0,
        }
    }

    fn word(&self, offset: u32) -> u32 {
        self.words[(offset / 4) as usize]
    }

    fn camera_mode(&self) -> bool {
        self.word(CONF2) & (LCD_EN | CAMERA_EN) == LCD_EN | CAMERA_EN
    }

    /// Line `index` as FIFO words, split at each EOF, if it is captured.
    fn end_line(&mut self, index: u32, shift: u32) -> Vec<(Vec<u8>, bool)> {
        let capture = self.word(CONF) & RX_START != 0 && self.word(FIFO_CONF) & DSCR_EN != 0;
        if !capture {
            return Vec::new();
        }
        let Some((samples, _)) = self.tl.line(index) else {
            return Vec::new();
        };
        let samples: Vec<u16> = samples
            .iter()
            .map(|&s| (u32::from(s) << shift) as u16)
            .collect();
        let pairs = (self.word(FIFO_CONF) >> RX_FIFO_MOD_SHIFT) & 7 < 2;
        let mut words = Vec::with_capacity(samples.len());
        for s in samples {
            if !pairs {
                words.push(u32::from(s));
            } else if let Some(first) = self.half.take() {
                words.push((u32::from(first) << 16) | u32::from(s));
            } else {
                self.half = Some(s);
            }
        }
        let eof_num = self.word(RXEOF_NUM);
        let mut out: Vec<(Vec<u8>, bool)> = Vec::new();
        let mut cur = Vec::new();
        for w in words {
            cur.extend_from_slice(&w.to_le_bytes());
            self.rx_words = self.rx_words.wrapping_add(1);
            if eof_num != 0 && self.rx_words >= eof_num {
                self.rx_words = 0;
                out.push((core::mem::take(&mut cur), true));
            }
        }
        if !cur.is_empty() {
            out.push((cur, false));
        }
        out
    }

    /// The level the sensor drives on `VSYNC` now.
    fn vsync(&self) -> bool {
        if !self.tl.running() {
            return false;
        }
        match &self.tl.run {
            None => true,
            Some(r) => {
                let blank = r.next_line as usize >= r.frame.lines.len();
                blank == r.frame.timing.vsync_high_blank
            }
        }
    }
}

struct Shared {
    state: Mutex<State>,
    /// The in-link walk. Never locked together with `state`.
    rx: Mutex<Walker>,
    port: Arc<DvpPort>,
    bus: Mutex<Option<Weak<AddressSpace>>>,
    requester: AtomicU32,
    shift: u32,
    irq: OutPin,
    vsync: OutPin,
    lazy: Lazy,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared").finish_non_exhaustive()
    }
}

impl Shared {
    fn drive(&self) {
        let (irq, vsync) = {
            let s = self.state.lock();
            (s.word(INT_RAW) & s.word(INT_ENA) & INT_MASK != 0, s.vsync())
        };
        self.irq.drive(irq);
        self.vsync.drive(vsync);
    }

    fn raise(&self, causes: u32) {
        let mut bits = 0;
        for (c, b) in [
            (cause::DONE, IN_DONE),
            (cause::EOF, IN_SUC_EOF),
            (cause::DSCR_ERR, IN_DSCR_ERR),
            (cause::DSCR_EMPTY, IN_DSCR_EMPTY),
        ] {
            if causes & c != 0 {
                bits |= b;
            }
        }
        if bits != 0 {
            self.state.lock().words[(INT_RAW / 4) as usize] |= bits;
        }
    }

    /// Hand bytes to the in-link. No lock held.
    fn receive(&self, data: &[u8], eof: bool) {
        let bus = self.bus.lock().as_ref().and_then(Weak::upgrade);
        let Some(bus) = bus else {
            return;
        };
        let attrs =
            MemAttrs::DEFAULT.with_requester(RequesterId(self.requester.load(Ordering::Relaxed)));
        let rules = Rules {
            check_owner: self.state.lock().word(LC_CONF) & CHECK_OWNER != 0,
            buffer_ok: any_buffer,
            write_back: false,
        };
        let (_, causes) = dmadesc::receive(&self.rx, &bus, attrs, &rules, data, eof);
        self.raise(causes);
    }

    fn advance_to(&self, target: u64) {
        let was = self.lazy.enter(true);
        loop {
            let due = {
                let mut s = self.state.lock();
                let due = s.tl.take(target);
                if due.is_none() {
                    self.lazy.publish(&s.tl);
                }
                due
            };
            let pushes = match due {
                None => break,
                Some(Due::Begin) => {
                    let frame = self.port.frame();
                    let mut s = self.state.lock();
                    s.tl.begin(frame);
                    self.lazy.publish(&s.tl);
                    Vec::new()
                }
                Some(Due::Line { index, .. }) => {
                    let mut s = self.state.lock();
                    let pushes = s.end_line(index, self.shift);
                    self.lazy.publish(&s.tl);
                    pushes
                }
            };
            for (bytes, eof) in pushes {
                self.receive(&bytes, eof);
            }
            self.drive();
        }
        self.lazy.enter(was);
    }

    fn read_reg(&self, offset: u32) -> u32 {
        let walk = || self.rx.lock().clone();
        match offset {
            FIFO_RD | INFIFO_POP | LC_STATE0 | LC_STATE1 | INT_CLR => 0,
            INT_ST => {
                let s = self.state.lock();
                s.word(INT_RAW) & s.word(INT_ENA) & INT_MASK
            }
            IN_LINK => {
                let park = if walk().parked() { LINK_PARK } else { 0 };
                self.state.lock().word(IN_LINK) | park
            }
            IN_EOF_DES_ADDR => walk().eof_addr,
            INLINK_DSCR => walk().next,
            INLINK_DSCR_BF0 => walk().current(),
            INLINK_DSCR_BF1 => walk().prev,
            STATE => 0x7, // the FIFO resets are done; TX idle
            o if (o as usize / 4) < REGS => self.state.lock().word(o),
            _ => 0,
        }
    }

    fn write_reg(&self, offset: u32, value: u32, mask: u32) {
        let bits = value & mask;
        // Turning camera mode on needs the sensor's blanking, asked first.
        let frame = (offset == CONF2).then(|| self.port.frame()).flatten();
        let mut moved = false;
        let mut link = None;
        {
            let mut s = self.state.lock();
            match offset {
                INT_CLR => s.words[(INT_RAW / 4) as usize] &= !(bits & INT_MASK),
                INT_RAW | INT_ST | STATE | IN_EOF_DES_ADDR | 0x38 | 0x40 | INLINK_DSCR
                | INLINK_DSCR_BF0 | INLINK_DSCR_BF1 | 0x54 | 0x58 | 0x5c | LC_STATE0
                | LC_STATE1 | FIFO_RD => {}
                IN_LINK | OUT_LINK => {
                    let slot = &mut s.words[(offset / 4) as usize];
                    *slot = merge(*slot, value, mask & LINK_ADDR);
                    if offset == IN_LINK {
                        link = Some(*slot & LINK_ADDR);
                    }
                }
                CONF2 => {
                    let was = s.camera_mode();
                    let slot = &mut s.words[(CONF2 / 4) as usize];
                    *slot = merge(*slot, value, mask);
                    let now = s.camera_mode();
                    if now && !was {
                        s.tl.start(frame.as_deref());
                        moved = true;
                    } else if was && !now {
                        s.tl.stop();
                        moved = true;
                    }
                }
                CONF => {
                    let slot = &mut s.words[(CONF / 4) as usize];
                    *slot = merge(*slot, value, mask);
                    if bits & (RX_RESET | RX_FIFO_RESET) != 0 {
                        s.half = None;
                        s.rx_words = 0;
                    }
                }
                o if (o as usize / 4) < REGS => {
                    let slot = &mut s.words[(o / 4) as usize];
                    *slot = merge(*slot, value, mask);
                }
                _ => {}
            }
            self.lazy.publish(&s.tl);
        }
        if let Some(addr) = link {
            let mut w = self.rx.lock();
            if bits & LINK_STOP != 0 {
                w.stop();
            }
            if bits & LINK_START != 0 {
                w.start(LINK_BASE | addr);
            }
            if bits & LINK_RESTART != 0 {
                w.restart();
            }
        }
        if offset == LC_CONF && bits & (IN_RST | AHBM_RST | AHBM_FIFO_RST) != 0 {
            self.rx.lock().reset();
        }
        self.drive();
        if moved {
            self.lazy.moved();
        }
    }
}

impl Block for Shared {
    fn read(&self, offset: u32, debug: bool) -> u32 {
        self.lazy.sync(MemAttrs::DEFAULT.with_debug(debug));
        self.read_reg(offset)
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        self.lazy.sync(MemAttrs::DEFAULT);
        self.write_reg(offset, value, mask);
    }
}

/// One ESP32 I2S controller, modelled in camera mode.
pub struct I2s {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for I2s {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("I2s").finish_non_exhaustive()
    }
}

impl I2s {
    /// Build one from properties: `sensor`, the DVP port its camera drives
    /// (default `"dvp0"`), and `data-shift`, the I2S data input the sensor's
    /// `D0` is routed to (0-8, default 0). The space its DMA masters is the
    /// object's `space = …`.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a bad or unknown property; [`Error::Config`] if
    /// the port name is already another kind of host object.
    pub fn new(props: &Props) -> Result<I2s> {
        let mut r = props.reader();
        let sensor = r.or_str("sensor", dvp::DEFAULT_PORT)?.to_string();
        let shift = r.or_range("data-shift", 0u64, 0..=8)? as u32;
        r.finish()?;
        Ok(I2s::with_port(dvp::attach(props, &sensor)?, shift))
    }

    /// A controller on `port`, the sensor's `D0` on data input `shift`.
    #[must_use]
    pub fn with_port(port: Arc<DvpPort>, shift: u32) -> I2s {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(0)),
            rx: Mutex::with_rank(LockRank::DEVICE, Walker::default()),
            port,
            bus: Mutex::with_rank(LockRank::LEAF, None),
            requester: AtomicU32::new(RequesterId::ANONYMOUS.0),
            shift: shift.min(8),
            irq: OutPin::default(),
            vsync: OutPin::default(),
            lazy: Lazy::new(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        I2s { shared, region }
    }

    /// The port its sensor drives.
    #[must_use]
    pub fn port(&self) -> &Arc<DvpPort> {
        &self.shared.port
    }

    /// Give it the space its DMA masters (what `bind` does).
    pub fn attach_space(&self, space: &Arc<AddressSpace>) {
        *self.shared.bus.lock() = Some(Arc::downgrade(space));
    }

    /// A register, as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.shared.read_reg(offset & !3)
    }

    /// A register write, as the guest makes it (without a scheduler).
    pub fn poke(&self, offset: u32, value: u32) {
        self.shared.write_reg(offset & !3, value, !0);
    }

    /// Run to `tick` of the pixel clock, as the scheduler does.
    pub fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }
}

/// The `esp32.i2s` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32 I2S0/I2S1 (TRM ch. 22) in camera slave mode: DVP frames through its in-link \
              DMA, with the EOF/done/empty interrupts; audio and the out-link are registers only",
    properties: &[
        PropertySpec {
            name: "sensor",
            kind: ValueKind::Str,
            required: false,
            summary: "the DVP port its camera sensor drives (default \"dvp0\")",
        },
        PropertySpec {
            name: "data-shift",
            kind: ValueKind::Uint,
            required: false,
            summary: "the I2S data input the sensor's D0 is routed to, 0-8 (default 0)",
        },
    ],
    construct: |props| Ok(Box::new(I2s::new(props)?)),
};

impl Device for I2s {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The sensor plugs itself into the port.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.shared.state.lock();
            *s = State::reset(s.tl.ticks);
            self.shared.lazy.publish(&s.tl);
        }
        {
            let mut w = self.shared.rx.lock();
            let epoch = w.epoch.wrapping_add(1);
            *w = Walker {
                epoch,
                ..Walker::default()
            };
        }
        self.shared.drive();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            "irq" => self.shared.irq.connect(source),
            "vsync" => self.shared.vsync.connect(source),
            _ => return Err(super::no_port(CLASS_NAME, port, "`irq` and `vsync`")),
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.shared.irq.forget();
        self.shared.vsync.forget();
        self.shared.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        w.write_seq_len(REGS as u64)?;
        for v in s.words {
            w.write_u32(v)?;
        }
        match s.half {
            None => w.write_bool(false)?,
            Some(h) => {
                w.write_bool(true)?;
                w.write_u16(h)?;
            }
        }
        w.write_u32(s.rx_words)?;
        s.tl.save(w)?;
        let walker = self.shared.rx.lock().clone();
        walker.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let n = r.read_seq_len(4)?;
        if n != REGS as u64 {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: {n} registers, expected {REGS}"
            )));
        }
        let mut words = [0u32; REGS];
        for v in &mut words {
            *v = r.read_u32()?;
        }
        let half = if r.read_bool()? {
            Some(r.read_u16()?)
        } else {
            None
        };
        let rx_words = r.read_u32()?;
        let tl = Timeline::load(r)?;
        let walker = Walker::load(r)?;
        {
            let mut s = self.shared.state.lock();
            *s = State {
                words,
                tl,
                half,
                rx_words,
            };
            self.shared.lazy.publish(&s.tl);
        }
        *self.shared.rx.lock() = walker;
        self.shared.irq.forget();
        self.shared.vsync.forget();
        self.shared.drive();
        Ok(())
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.lazy.ticks()
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.lazy.next_event()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.lazy.attach(handle);
    }
}

impl Instance for I2s {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "the I2S in-link DMA is a bus master and needs the space it writes \
                 (`space = mem`)",
            ),
        })?;
        self.attach_space(space);
        self.shared
            .requester
            .store(ctx.requester().0, Ordering::Relaxed);
        Ok(())
    }
}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(I2s::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("sensor", ValueKind::Str))
        .prop(PropSchema::new("data-shift", ValueKind::Uint).range(0, 8))
        .port("irq", PortDir::Out)
        .port("vsync", PortDir::Out)
        .region("")
        .region("regs")
}

#[cfg(test)]
mod tests;
