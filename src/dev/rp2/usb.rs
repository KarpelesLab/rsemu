//! The RP2350 USB controller (`USBCTRL`, datasheet §12.7).
//!
//! One full-speed controller that is a device or a host, with 4 kB of
//! dual-port RAM beside its registers. Class `rp.usb`:
//!
//! ```text
//! object usbctrl "rp.usb" { clock = clk_usb, clocks = "clocks", bus = "usb", port = 0 }
//! map mem 0x50100000 size 4K     = usbctrl.dpram
//! map mem 0x50110000 size 0x4000 = usbctrl
//! wire usbctrl.irq    -> cpu0.irq14      # USBCTRL_IRQ
//! wire resets.usbctrl -> usbctrl.reset
//! ```
//!
//! | Region | |
//! | --- | --- |
//! | `""`, `regs` | the register block, with the XOR/SET/CLR aliases |
//! | `dpram` | the dual-port RAM: no aliases, any access width |
//!
//! | Pin | |
//! | --- | --- |
//! | `irq` | out: `INTS != 0`, level |
//! | `reset` | in: the `RESETS` line ([`super::resetin`]) |
//! | `vbus-detect` | in: the controller's VBUS detect input. Unwired reads low, which is a Pico 2: its VBUS sense is on a GPIO the controller does not see, and firmware forces the signal through `USB_PWR` |
//!
//! `bus` and `port` name the port of a [`UsbBus`] that is this board's USB
//! socket. In device mode the block **plugs itself into that port** while its
//! pull-up is on, and whatever calls the bus's transaction methods — a host
//! controller, a test, [`bus::usb::host`](crate::bus::usb::host) — is the
//! host. In host mode it is that port's host, and drives whatever a machine
//! file or a test put there (the `host` submodule has that half). With nothing else on
//! the bus the firmware sees what an unplugged board sees: no bus reset, no
//! `SOF`, and the suspend that an idle bus is — or, as a host, an empty
//! socket.
//!
//! # The dual-port RAM
//!
//! The controller keeps no copy of it. Endpoint control words, buffer
//! control words and packet buffers are read **when a token arrives** and
//! written back when the transaction ends, exactly the bytes §12.7.3.8 says:
//! the eight bytes of a `SETUP` at offset zero, a received packet in its
//! buffer, and one 16-bit half of a buffer control word ("it does a 16-bit
//! write to the lower 2 bytes for buffer 0 and the upper 2 bytes for buffer
//! 1"). So the rest is the firmware's to use, which the boot ROM does: its
//! flash-boot workspace and the whole USB bootloader's stack live at the top
//! of this RAM.
//!
//! Offsets `0x100`–`0xfff` are therefore a real RAM region laid over the
//! aperture — a load or store there is a memory access, not a device call —
//! and only the first 256 bytes, the control words, are calls. That is also
//! what lets host mode send the next packet of a transfer on the write that
//! arms its buffer, with nothing polling.
//!
//! # Device mode
//!
//! Complete as §12.7.3.8 describes it, for all sixteen endpoints in both
//! directions:
//!
//! * **`SETUP`** is always accepted on endpoint 0: the packet goes to offset
//!   0, `EP_STALL_ARM` is cleared, `SIE_STATUS.SETUP_REC` is set.
//! * **`IN`**: `STALL` in the buffer control word (and, on endpoint 0, its
//!   `EP_STALL_ARM` bit) answers `STALL`; `AVAILABLE` with `FULL` sends the
//!   buffer with the PID the word names; anything else is a `NAK`. On the
//!   host's `ACK` the half is rewritten with only length, PID and `LAST`.
//! * **`OUT`**: `AVAILABLE` without `FULL` takes the packet, writes the
//!   received length and `FULL` back, and raises `RX_SHORT_PACKET` when it
//!   was shorter than the length the word asked for.
//! * **Double buffering**: the buffer select is the controller's own and
//!   flips after each buffer; `SEL` (bit 12) puts it back to buffer 0.
//!   `BUFF_STATUS` follows the endpoint's interrupt-per-buffer or
//!   per-two-buffers choice, `BUFF_CPU_SHOULD_HANDLE` says which buffer, and
//!   a second buffer completed behind an unacknowledged first sets the bit
//!   again the moment it is cleared.
//! * **Isochronous** endpoints send and receive `DATA0` with no handshake,
//!   up to 1023 bytes, their second buffer at the offset bits 28:27 choose.
//! * `EP_ABORT` makes an endpoint `NAK` and sets `EP_ABORT_DONE` at once —
//!   a transaction here is atomic, so the endpoint is always idle.
//!   `EP_STATUS_STALL_NAK` records a `NAK` or `STALL` sent by an endpoint
//!   that asked for the interrupt.
//! * **Connection**: `SIE_STATUS.CONNECTED` is the pull-up actually on the
//!   bus — controller enabled in device mode, `PULLUP_EN`, the transceiver
//!   powered and not isolated (`MAIN_CTRL.PHY_ISO`), muxed to the PHY, VBUS
//!   detected (the pin, or `USB_PWR`'s override) and `clk_usb` running.
//! * **Suspend**: three milliseconds of an idle bus (USB 2.0 §7.1.7.6)
//!   sets `SUSPENDED`; any activity ends it and sets `RESUME`
//!   (`LINESTATE_TUNING.DEV_LS_WAKE_FIX`, on by default). A host that sends
//!   no `SOF` — and no host at all — therefore suspends the device, as the
//!   datasheet's note under §12.7.3.8.4 says a real one does.
//!   `SIE_CTRL.RESUME` signals remote wakeup on the bus.
//! * `SOF_RD`, `SOF_TIMESTAMP_RAW`/`_LAST`, every `INTR` source with its
//!   documented way of clearing it, `INTE`/`INTF`/`INTS`.
//!
//! # What costs time
//!
//! One tick of the device's domain is one cycle of `clk_usb` (48 MHz). The
//! only thing the device side schedules is the suspend timer, which a `SOF`
//! pushes back without an event: a block nobody talks to costs one event,
//! three milliseconds after its pull-up goes on, and nothing after it.
//!
//! # Decisions the datasheet does not make
//!
//! * **`CONNECTED` needs VBUS.** The register says only "Device: connected";
//!   TinyUSB's unplug detection reads it as following VBUS, and a device
//!   may not drive its pull-up without VBUS (USB 2.0 §7.1.5).
//! * **A data PID that does not match** raises `DATA_SEQ_ERROR` and the
//!   endpoint's `EP_RX_ERROR` bit, and the packet is acknowledged and
//!   dropped — what USB 2.0 §8.6.4 has a receiver do with a retransmission.
//!   A host that does not say which PID it sent is taken to have sent the
//!   one expected.
//! * **A packet longer than its buffer** is cut at the buffer (64 bytes,
//!   1023 isochronous).
//! * **`RX_SHORT_PACKET` holds the buffer select** only on endpoint 0 with
//!   `EP0_STOP_ON_SHORT_PACKET`: the datasheet names no enable for the other
//!   endpoints, and the boot ROM's double-buffered bulk `OUT` endpoints rely
//!   on the select flipping after a short packet.
//! * **A bus reset** sets `SIE_STATUS.BUS_RESET` and changes nothing else:
//!   firmware clears the address itself (TinyUSB and the ROM both do).
//! * **The dual-port RAM answers while the block is held in reset** and
//!   keeps its contents through one. The datasheet says only that software
//!   "must take the USB controller out of reset" first.
//!
//! # Not modelled
//!
//! * Line-level faults: `RX_TIMEOUT`, `RX_OVERFLOW`, `BIT_STUFF_ERROR`,
//!   `CRC_ERROR` and `EP_TX_ERROR` never set in device mode, and
//!   `DEV_SM_WATCHDOG` never fires. `SM_STATE` reads idle.
//! * `USBPHY_DIRECT`, its override, `USBPHY_TRIM`, `LINESTATE_TUNING`,
//!   `SIE_CTRL.DIRECT_*`/`RPU_OPT` and `USB_MUXING.SWAP_DPDM`/`SOFTCON`
//!   are storage. `TO_EXTPHY`/`TO_DIGITAL_PAD` route nowhere: only the
//!   internal PHY reaches the bus.
//! * DP/DM as GPIO (`USBPHY_AS_GPIO` only takes the controller off the bus).
//! * The fetch restriction on the RAM. `ACCESSCTRL` filters the registers
//!   (`sysctl`); the dual-port RAM is never filtered, being RAM.
//! * A change of `clk_usb` or of the reset line is seen at the next register
//!   write, token or reset, not at the instant.
//!
//! Sources: the RP2350 datasheet §12.7; pico-sdk `hardware/regs/usb.h` and
//! `hardware/structs/usb_dpram.h` (BSD-3-Clause) for offsets and masks;
//! TinyUSB's `dcd_rp2040.c`, `hcd_rp2040.c` and `rp2040_usb.c` (MIT) and the
//! boot ROM's `usb_device.c` (BSD-3-Clause) for what firmware does with the
//! block; USB 2.0 for the bus. No emulator source of any licence was
//! consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::usb::{
    Completion, DataPid, DeviceAddress, SetupPacket, Speed, Status, UsbBus, UsbDevice, buses,
};
use crate::core::device::{
    Device, DeviceClass, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{Mapping, MemAttrs, MemOps, MemResult, RamStore, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU32, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::clocks::{Clock, Rates};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

mod host;

const CLASS_NAME: &str = "rp.usb";
/// 2: the host engine's state follows the device side's.
const STATE_VERSION: u32 = 2;

/// How many bytes of dual-port RAM there are.
pub const DPRAM_BYTES: u64 = 0x1000;
/// The control words: the part of the RAM that is a device call.
const CTL_BYTES: usize = 0x100;
/// The RAM above the control words.
const DATA_BYTES: u64 = DPRAM_BYTES - CTL_BYTES as u64;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";
/// The VBUS detect input.
pub const VBUS_PIN: &str = "vbus-detect";

/// `clk_usb` cycles in a millisecond: the frame.
pub const FRAME_TICKS: u64 = 48_000;
/// An idle bus is a suspend after 3 ms (USB 2.0 §7.1.7.6).
const SUSPEND_TICKS: u64 = 3 * FRAME_TICKS;
const NO_EVENT: u64 = u64::MAX;

// -- registers (pico-sdk hardware/regs/usb.h) ---------------------------------

const ADDR_ENDP: u64 = 0x00;
const ADDR_ENDP15: u64 = 0x3c;
const MAIN_CTRL: u64 = 0x40;
const SOF_WR: u64 = 0x44;
const SOF_RD: u64 = 0x48;
const SIE_CTRL: u64 = 0x4c;
const SIE_STATUS: u64 = 0x50;
const INT_EP_CTRL: u64 = 0x54;
const BUFF_STATUS: u64 = 0x58;
const BUFF_CPU_SHOULD_HANDLE: u64 = 0x5c;
const EP_ABORT: u64 = 0x60;
const EP_ABORT_DONE: u64 = 0x64;
const EP_STALL_ARM: u64 = 0x68;
const NAK_POLL: u64 = 0x6c;
const EP_STATUS_STALL_NAK: u64 = 0x70;
const USB_MUXING: u64 = 0x74;
const USB_PWR: u64 = 0x78;
const USBPHY_DIRECT: u64 = 0x7c;
const USBPHY_DIRECT_OVERRIDE: u64 = 0x80;
const USBPHY_TRIM: u64 = 0x84;
const LINESTATE_TUNING: u64 = 0x88;
const INTR: u64 = 0x8c;
const INTE: u64 = 0x90;
const INTF: u64 = 0x94;
const INTS: u64 = 0x98;
const SOF_TIMESTAMP_RAW: u64 = 0x100;
const SOF_TIMESTAMP_LAST: u64 = 0x104;
const SM_STATE: u64 = 0x108;
const EP_TX_ERROR: u64 = 0x10c;
const EP_RX_ERROR: u64 = 0x110;
const DEV_SM_WATCHDOG: u64 = 0x114;

const ADDR_ENDP_MASK: u32 = 0x000f_007f;
const ADDR_ENDPN_MASK: u32 = 0x060f_007f;
const ADDR_ADDRESS: u32 = 0x7f;

const MAIN_CTRL_MASK: u32 = 0x8000_0007;
const MAIN_CTRL_RESET: u32 = MAIN_PHY_ISO;
const MAIN_PHY_ISO: u32 = 1 << 2;
const MAIN_HOST: u32 = 1 << 1;
const MAIN_EN: u32 = 1 << 0;

const SIE_CTRL_MASK: u32 = 0xff0f_bf5f;
const SIE_CTRL_RESET: u32 = SIE_PULLDOWN_EN;
const SIE_EP0_INT_STALL: u32 = 1 << 31;
const SIE_EP0_DOUBLE_BUF: u32 = 1 << 30;
const SIE_EP0_INT_1BUF: u32 = 1 << 29;
const SIE_EP0_INT_2BUF: u32 = 1 << 28;
const SIE_EP0_INT_NAK: u32 = 1 << 27;
const SIE_EP0_STOP_ON_SHORT: u32 = 1 << 19;
const SIE_TRANSCEIVER_PD: u32 = 1 << 18;
const SIE_PULLUP_EN: u32 = 1 << 16;
const SIE_PULLDOWN_EN: u32 = 1 << 15;
const SIE_RESET_BUS: u32 = 1 << 13;
const SIE_RESUME: u32 = 1 << 12;
const SIE_STOP_TRANS: u32 = 1 << 4;
const SIE_START_TRANS: u32 = 1 << 0;
/// The self-clearing strobes: never stored.
const SIE_STROBES: u32 = SIE_RESET_BUS | SIE_RESUME | SIE_STOP_TRANS | SIE_START_TRANS;

const ST_DATA_SEQ_ERROR: u32 = 1 << 31;
const ST_ACK_REC: u32 = 1 << 30;
const ST_STALL_REC: u32 = 1 << 29;
const ST_RX_TIMEOUT: u32 = 1 << 27;
const ST_RX_OVERFLOW: u32 = 1 << 26;
const ST_BIT_STUFF_ERROR: u32 = 1 << 25;
const ST_CRC_ERROR: u32 = 1 << 24;
const ST_ENDPOINT_ERROR: u32 = 1 << 23;
const ST_BUS_RESET: u32 = 1 << 19;
const ST_TRANS_COMPLETE: u32 = 1 << 18;
const ST_SETUP_REC: u32 = 1 << 17;
const ST_CONNECTED: u32 = 1 << 16;
const ST_RX_SHORT_PACKET: u32 = 1 << 12;
const ST_RESUME: u32 = 1 << 11;
const ST_VBUS_OVER_CURR: u32 = 1 << 10;
const ST_SPEED: u32 = 0b11 << 8;
const ST_SUSPENDED: u32 = 1 << 4;
const ST_LINE_STATE_SHIFT: u32 = 2;
const ST_VBUS_DETECTED: u32 = 1 << 0;
/// The write-one-to-clear flags `SIE_STATUS` latches.
const ST_LATCHED: u32 = 0xff8e_1800;

/// `LINE_STATE`, as pico-sdk's RP2040 enumeration fix decodes it.
const LINE_J: u32 = 0b01;

const INT_EP_CTRL_MASK: u32 = 0x0000_fffe;
const EP_STALL_ARM_MASK: u32 = 0x3;

const NAK_POLL_RESET: u32 = 0x0010_0010;
const NAK_POLL_RW: u32 = 0x07ff_03ff;
const NAK_EPX_STOPPED: u32 = 1 << 27;

const MUXING_MASK: u32 = 0x8000_001f;
const MUXING_RESET: u32 = MUX_TO_PHY;
const MUX_AS_GPIO: u32 = 1 << 4;
const MUX_TO_PHY: u32 = 1 << 0;

const PWR_MASK: u32 = 0x3f;
const PWR_OVERCURR_EN: u32 = 1 << 5;
const PWR_OVERCURR: u32 = 1 << 4;
const PWR_VBUS_DETECT_EN: u32 = 1 << 3;
const PWR_VBUS_DETECT: u32 = 1 << 2;

/// `USBPHY_DIRECT` without its read-only receiver and over-voltage bits.
const PHY_DIRECT_RW: u32 = 0x0380_ff77;
const PHY_OVERRIDE_MASK: u32 = 0x0007_9fff;
const PHY_TRIM_MASK: u32 = 0x1f1f;
const LINESTATE_MASK: u32 = 0xfff;
const LINESTATE_RESET: u32 = 0xf8;

const INT_MASK: u32 = 0x00ff_ffff;
const INT_EPX_STOPPED: u32 = 1 << 23;
const INT_ENDPOINT_ERROR: u32 = 1 << 21;
const INT_RX_SHORT_PACKET: u32 = 1 << 20;
const INT_EP_STALL_NAK: u32 = 1 << 19;
const INT_ABORT_DONE: u32 = 1 << 18;
const INT_DEV_SOF: u32 = 1 << 17;
const INT_SETUP_REQ: u32 = 1 << 16;
const INT_DEV_RESUME: u32 = 1 << 15;
const INT_DEV_SUSPEND: u32 = 1 << 14;
const INT_DEV_CONN_DIS: u32 = 1 << 13;
const INT_BUS_RESET: u32 = 1 << 12;
const INT_VBUS_DETECT: u32 = 1 << 11;
const INT_STALL: u32 = 1 << 10;
const INT_ERROR_CRC: u32 = 1 << 9;
const INT_ERROR_BIT_STUFF: u32 = 1 << 8;
const INT_ERROR_RX_OVERFLOW: u32 = 1 << 7;
const INT_ERROR_RX_TIMEOUT: u32 = 1 << 6;
const INT_ERROR_DATA_SEQ: u32 = 1 << 5;
const INT_BUFF_STATUS: u32 = 1 << 4;
const INT_TRANS_COMPLETE: u32 = 1 << 3;
const INT_HOST_SOF: u32 = 1 << 2;
const INT_HOST_RESUME: u32 = 1 << 1;
const INT_HOST_CONN_DIS: u32 = 1 << 0;

const TIMESTAMP_MASK: u64 = 0x001f_ffff;
/// `DEV_SM_WATCHDOG` without `FIRED`, which never sets.
const WATCHDOG_RW: u32 = 0x000f_ffff;

// -- the dual-port RAM (hardware/structs/usb_dpram.h, datasheet Table 1303) ---

/// Endpoint control of endpoint 1 `IN`; eight bytes an endpoint, `OUT` at +4.
const EP_CTRL_BASE: usize = 0x08;
/// Buffer control of endpoint 0 `IN`; eight bytes an endpoint, `OUT` at +4.
const BUF_CTRL_BASE: usize = 0x80;
/// Endpoint 0's buffer, shared by both directions; buffer 1 follows it.
const EP0_BUFFER: usize = 0x100;

const EP_CTRL_ENABLE: u32 = 1 << 31;
const EP_CTRL_DOUBLE: u32 = 1 << 30;
const EP_CTRL_PER_BUFFER: u32 = 1 << 29;
const EP_CTRL_PER_TWO: u32 = 1 << 28;
const EP_CTRL_TYPE_SHIFT: u32 = 26;
const EP_CTRL_INT_STALL: u32 = 1 << 17;
const EP_CTRL_INT_NAK: u32 = 1 << 16;
const EP_CTRL_ADDR: u32 = 0xffc0;
const EP_TYPE_ISO: u32 = 1;

const BUF_FULL: u32 = 1 << 15;
const BUF_LAST: u32 = 1 << 14;
const BUF_PID: u32 = 1 << 13;
const BUF_SEL: u32 = 1 << 12;
const BUF_STALL: u32 = 1 << 11;
const BUF_AVAIL: u32 = 1 << 10;
const BUF_LEN: u32 = 0x3ff;
const BUF_ISO_OFFSET_SHIFT: u32 = 27;

/// The largest packet a control, bulk or interrupt buffer holds.
const MAX_PACKET: usize = 64;
/// And an isochronous one.
const MAX_ISO_PACKET: usize = 1023;

/// The bit of endpoint `n` in `BUFF_STATUS` and its siblings: `IN` even,
/// `OUT` odd.
const fn ep_bit(n: usize, out: bool) -> u32 {
    1 << (2 * n + out as usize)
}

/// What an endpoint's control word says, or `SIE_CTRL` for endpoint 0.
#[derive(Debug, Clone, Copy)]
struct EpCfg {
    double: bool,
    per_buffer: bool,
    per_two: bool,
    iso: bool,
    int_stall: bool,
    int_nak: bool,
    /// Where buffer 0 is in the RAM.
    base: usize,
}

impl EpCfg {
    /// Decode an endpoint control word; `None` for a disabled endpoint.
    fn decode(ctrl: u32) -> Option<EpCfg> {
        (ctrl & EP_CTRL_ENABLE != 0).then_some(EpCfg {
            double: ctrl & EP_CTRL_DOUBLE != 0,
            per_buffer: ctrl & EP_CTRL_PER_BUFFER != 0,
            per_two: ctrl & EP_CTRL_PER_TWO != 0,
            iso: (ctrl >> EP_CTRL_TYPE_SHIFT) & 3 == EP_TYPE_ISO,
            int_stall: ctrl & EP_CTRL_INT_STALL != 0,
            int_nak: ctrl & EP_CTRL_INT_NAK != 0,
            base: (ctrl & EP_CTRL_ADDR) as usize,
        })
    }

    /// Where buffer `which` is, given the endpoint's buffer control word.
    fn buffer(&self, which: bool, buf_ctrl: u32) -> usize {
        if !which {
            self.base
        } else if self.iso {
            // "Double buffer offset for isochronous mode (0 = 128, 1 = 256,
            // 2 = 512, 3 = 1024)."
            self.base + (128 << ((buf_ctrl >> BUF_ISO_OFFSET_SHIFT) & 3))
        } else {
            self.base + MAX_PACKET
        }
    }

    fn capacity(&self) -> usize {
        if self.iso { MAX_ISO_PACKET } else { MAX_PACKET }
    }
}

/// Everything a reset puts back, and the first 256 bytes of the RAM.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    addr_endp: [u32; 16],
    main_ctrl: u32,
    /// `SOF_RD`: the last frame number seen, or sent.
    sof_rd: u32,
    sie_ctrl: u32,
    /// The latched, write-one-to-clear half of `SIE_STATUS`.
    sie_status: u32,
    int_ep_ctrl: u32,
    buff_status: u32,
    should_handle: u32,
    /// Endpoints with a second completed buffer waiting behind a
    /// `BUFF_STATUS` bit that has not been cleared yet.
    second_done: u32,
    ep_abort: u32,
    ep_abort_done: u32,
    ep_stall_arm: u32,
    nak_poll: u32,
    stall_nak: u32,
    muxing: u32,
    pwr: u32,
    phy_direct: u32,
    phy_override: u32,
    phy_trim: u32,
    linestate: u32,
    inte: u32,
    intf: u32,
    /// The `INTR` bits that are events rather than a view of a register:
    /// the two `SOF`s, the two connection changes, the suspend change.
    latch: u32,
    sof_last: u32,
    ep_tx_error: u32,
    ep_rx_error: u32,
    watchdog: u32,
    /// The controller's own buffer select, a bit an endpoint and direction.
    buf_sel: u32,
    /// Device mode: on the bus.
    connected: bool,
    suspended: bool,
    /// The tick an idle bus becomes a suspend at, or [`NO_EVENT`].
    suspend_at: u64,
    /// Host mode's engine.
    host: host::HostState,
    /// The control words: RAM offsets `0x00`–`0xff`.
    ctl: [u8; CTL_BYTES],
    tick: u64,
}

impl State {
    fn power_on() -> State {
        State {
            addr_endp: [0; 16],
            main_ctrl: MAIN_CTRL_RESET,
            sof_rd: 0,
            sie_ctrl: SIE_CTRL_RESET,
            sie_status: 0,
            int_ep_ctrl: 0,
            buff_status: 0,
            should_handle: 0,
            second_done: 0,
            ep_abort: 0,
            ep_abort_done: 0,
            ep_stall_arm: 0,
            nak_poll: NAK_POLL_RESET,
            stall_nak: 0,
            muxing: MUXING_RESET,
            pwr: 0,
            phy_direct: 0,
            phy_override: 0,
            phy_trim: PHY_TRIM_MASK,
            linestate: LINESTATE_RESET,
            inte: 0,
            intf: 0,
            latch: 0,
            sof_last: 0,
            ep_tx_error: 0,
            ep_rx_error: 0,
            watchdog: 0,
            buf_sel: 0,
            connected: false,
            suspended: false,
            suspend_at: NO_EVENT,
            host: host::HostState::idle(),
            ctl: [0; CTL_BYTES],
            tick: 0,
        }
    }

    fn enabled(&self) -> bool {
        self.main_ctrl & MAIN_EN != 0
    }

    fn device_mode(&self) -> bool {
        self.enabled() && self.main_ctrl & MAIN_HOST == 0
    }

    fn host_mode(&self) -> bool {
        self.enabled() && self.main_ctrl & MAIN_HOST != 0
    }

    /// Whether the PHY is the controller's to use and powered.
    fn phy_usable(&self) -> bool {
        self.main_ctrl & MAIN_PHY_ISO == 0
            && self.sie_ctrl & SIE_TRANSCEIVER_PD == 0
            && self.muxing & MUX_TO_PHY != 0
            && self.muxing & MUX_AS_GPIO == 0
    }

    fn vbus(&self, pin: bool) -> bool {
        if self.pwr & PWR_VBUS_DETECT_EN != 0 {
            self.pwr & PWR_VBUS_DETECT != 0
        } else {
            pin
        }
    }

    fn next_event(&self) -> u64 {
        self.suspend_at.min(self.host.next_event())
    }

    fn ctl32(&self, off: usize) -> u32 {
        u32::from_le_bytes([
            self.ctl[off],
            self.ctl[off + 1],
            self.ctl[off + 2],
            self.ctl[off + 3],
        ])
    }

    fn set_ctl16(&mut self, off: usize, value: u16) {
        self.ctl[off..off + 2].copy_from_slice(&value.to_le_bytes());
    }

    /// Endpoint `n`'s configuration in device mode.
    fn device_ep(&self, n: usize, out: bool) -> Option<EpCfg> {
        if n == 0 {
            // "there is no endpoint control register for EP0. Its buffers
            // begin at 0x100 [...] the interrupt enable controls for EP0 come
            // from SIE_CTRL."
            return Some(EpCfg {
                double: self.sie_ctrl & SIE_EP0_DOUBLE_BUF != 0,
                per_buffer: self.sie_ctrl & SIE_EP0_INT_1BUF != 0,
                per_two: self.sie_ctrl & SIE_EP0_INT_2BUF != 0,
                iso: false,
                int_stall: self.sie_ctrl & SIE_EP0_INT_STALL != 0,
                int_nak: self.sie_ctrl & SIE_EP0_INT_NAK != 0,
                base: EP0_BUFFER,
            });
        }
        EpCfg::decode(self.ctl32(EP_CTRL_BASE + 8 * (n - 1) + 4 * usize::from(out)))
    }

    /// Any bus activity: it ends a suspend and restarts the idle timer.
    fn activity(&mut self) {
        if !self.connected {
            return;
        }
        if self.suspended {
            self.suspended = false;
            self.latch |= INT_DEV_SUSPEND;
            self.sie_status |= ST_RESUME;
        }
        self.suspend_at = self.tick.saturating_add(SUSPEND_TICKS);
    }

    /// Record that buffer `which` of the endpoint at `bit` is done.
    fn buffer_done(&mut self, bit: u32, which: bool, cfg: &EpCfg) {
        if !(cfg.per_buffer || (cfg.per_two && which)) {
            return;
        }
        if self.buff_status & bit != 0 && cfg.double && cfg.per_buffer {
            // "It is possible for 2 buffers to be completed, so clearing the
            // buffer status bit may instantly re set it."
            self.second_done |= bit;
            return;
        }
        self.buff_status |= bit;
        self.should_handle = (self.should_handle & !bit) | if which { bit } else { 0 };
    }

    /// A write of ones to `BUFF_STATUS`.
    fn clear_buff_status(&mut self, ones: u32) {
        let again = ones & self.second_done;
        self.second_done &= !ones;
        self.should_handle ^= again;
        self.buff_status &= !(ones & !again);
    }

    /// `INTR`. `pin` is the VBUS input and `live` whether `clk_usb` runs.
    fn intr(&self, pin: bool) -> u32 {
        let st = self.sie_status;
        let from = |flag: u32, int: u32| if st & flag != 0 { int } else { 0 };
        let any = |reg: u32, int: u32| if reg != 0 { int } else { 0 };
        let resume = if self.host_mode() {
            INT_HOST_RESUME
        } else {
            INT_DEV_RESUME
        };
        self.latch
            | from(ST_TRANS_COMPLETE, INT_TRANS_COMPLETE)
            | any(self.buff_status, INT_BUFF_STATUS)
            | from(ST_DATA_SEQ_ERROR, INT_ERROR_DATA_SEQ)
            | from(ST_RX_TIMEOUT, INT_ERROR_RX_TIMEOUT)
            | from(ST_RX_OVERFLOW, INT_ERROR_RX_OVERFLOW)
            | from(ST_BIT_STUFF_ERROR, INT_ERROR_BIT_STUFF)
            | from(ST_CRC_ERROR, INT_ERROR_CRC)
            | from(ST_STALL_REC, INT_STALL)
            | if self.vbus(pin) { INT_VBUS_DETECT } else { 0 }
            | from(ST_BUS_RESET, INT_BUS_RESET)
            | from(ST_RESUME, resume)
            | from(ST_SETUP_REC, INT_SETUP_REQ)
            | any(self.ep_abort_done, INT_ABORT_DONE)
            | any(self.stall_nak, INT_EP_STALL_NAK)
            | from(ST_RX_SHORT_PACKET, INT_RX_SHORT_PACKET)
            | from(ST_ENDPOINT_ERROR, INT_ENDPOINT_ERROR)
            | any(self.nak_poll & NAK_EPX_STOPPED, INT_EPX_STOPPED)
    }

    fn ints(&self, pin: bool) -> u32 {
        (self.intr(pin) | self.intf) & self.inte
    }

    /// The suspend timer ran out at `at`.
    fn event(&mut self, at: u64) {
        if self.suspend_at <= at {
            self.suspend_at = NO_EVENT;
            if self.connected && !self.suspended {
                self.suspended = true;
                self.latch |= INT_DEV_SUSPEND;
            }
        }
    }
}

/// What a register write leaves to do once the lock is released.
#[derive(Debug, Default, Clone, Copy)]
struct After {
    /// The pull-up, the mode or the power may have changed.
    settle: bool,
    /// `SIE_CTRL.RESUME`: signal remote wakeup.
    wakeup: bool,
    /// Host mode has something to do on the bus.
    host: bool,
}

/// The shared half: the registers, the RAM and the bus.
struct Registers {
    state: Mutex<State>,
    /// RAM offsets `0x100`–`0xfff`.
    data: Arc<RamStore>,
    irq: Mutex<Option<WireSource>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    reset: ResetInput,
    /// The `vbus-detect` input's level.
    vbus: AtomicBool,
    vbus_pins: Mutex<Vec<Arc<VbusPin>>>,
    /// `rp.clocks`' rates, if the machine named it: `clk_usb` has to run.
    rates: Mutex<Option<Arc<Rates>>>,
    bus: Arc<UsbBus>,
    port: u8,
    /// `1` while the device half is plugged into the bus. A latch following
    /// [`State::connected`], not guest state.
    attached: AtomicU32,
    /// This block as the bus sees it. Holds a [`Weak`] back here.
    gadget: Mutex<Option<Arc<Gadget>>>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("port", &self.port);
        s.field("attached", &(self.attached.load(Ordering::Relaxed) != 0));
        match self.state.try_lock() {
            Some(state) => s.field("main_ctrl", &state.main_ctrl),
            None => s.field("state", &"<locked>"),
        };
        s.finish_non_exhaustive()
    }
}

impl Registers {
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        self.next_event.store(state.next_event(), Ordering::Relaxed);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Whether `clk_usb` is running. A board that names no `rp.clocks` has
    /// one that always is.
    fn clock_running(&self) -> bool {
        let rates = self.rates.lock().clone();
        rates.is_none_or(|rates| !rates.hz(Clock::USB).is_zero())
    }

    fn vbus_pin(&self) -> bool {
        self.vbus.load(Ordering::Relaxed)
    }

    /// Drive `irq`. Called with **no lock held**.
    fn refresh_irq(&self) {
        let level = self.state.lock().ints(self.vbus_pin()) != 0;
        let irq = self.irq.lock().clone();
        if let Some(irq) = irq {
            irq.set(Level::from_bool(level));
        }
    }

    // -- the RAM ----------------------------------------------------------

    /// Read RAM offset `off` onward. Bytes past the end read zero.
    fn ram_read(&self, state: &State, off: usize, dst: &mut [u8]) {
        for (i, byte) in dst.iter_mut().enumerate() {
            let at = off + i;
            *byte = if at < CTL_BYTES {
                state.ctl[at]
            } else {
                self.data.read_u8((at - CTL_BYTES) as u64).unwrap_or(0)
            };
        }
    }

    /// Write RAM offset `off` onward. Bytes past the end are dropped.
    fn ram_write(&self, state: &mut State, off: usize, src: &[u8]) {
        for (i, byte) in src.iter().enumerate() {
            let at = off + i;
            if at < CTL_BYTES {
                state.ctl[at] = *byte;
            } else {
                let _ = self.data.write_u8((at - CTL_BYTES) as u64, *byte);
            }
        }
    }

    // -- time --------------------------------------------------------------

    fn advance_to(&self, tick: u64) {
        let (fired, host) = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            if state.next_event() == NO_EVENT {
                // Nothing is pending, which is nearly always: the cursor
                // moves and that is all.
                state.tick = tick;
                self.tick.store(tick, Ordering::Relaxed);
                return;
            }
            let mut fired = false;
            if self.clock_running() {
                loop {
                    let at = state.next_event();
                    if at > tick {
                        break;
                    }
                    state.tick = state.tick.max(at);
                    state.event(at);
                    host::event(&mut state, at);
                    fired = true;
                }
            } else {
                // A stopped clock counts nothing: what was pending is as far
                // away as it was. The cursor is the domain's, and moves.
                let slide = tick - state.tick;
                if state.suspend_at != NO_EVENT {
                    state.suspend_at = state.suspend_at.saturating_add(slide);
                }
                state.host.slide(slide);
            }
            state.tick = tick;
            let host = state.host.work_due();
            self.republish(&state);
            (fired, host)
        };
        if host {
            host::run(self);
        }
        if fired || host {
            self.refresh_irq();
        }
    }

    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    /// Catch up before something that is not a register access: a token, a
    /// wire.
    fn sync_event(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    // -- the bus -----------------------------------------------------------

    /// Bring `CONNECTED` and the bus attachment in line with the registers.
    /// `now` is where the write that caused it stands, when that is known.
    /// Called with **no lock held**: it reaches the fabric.
    fn settle(&self, now: Option<u64>) {
        let live = self.clock_running() && !self.reset.held();
        let pin = self.vbus_pin();
        let want = {
            let mut state = self.state.lock();
            let want = live
                && state.device_mode()
                && state.phy_usable()
                && state.sie_ctrl & SIE_PULLUP_EN != 0
                && state.vbus(pin);
            if want != state.connected {
                state.connected = want;
                state.latch |= INT_DEV_CONN_DIS;
                state.suspended = false;
                state.suspend_at = if want {
                    // The bus is idle from here until a host says otherwise.
                    now.unwrap_or(0)
                        .max(state.tick)
                        .saturating_add(SUSPEND_TICKS)
                } else {
                    NO_EVENT
                };
            }
            self.republish(&state);
            want
        };
        self.plug(want);
        host::settle(self, live, now);
    }

    /// Put the gadget in its port or take it out.
    fn plug(&self, want: bool) {
        if want {
            if self
                .attached
                .compare_exchange(0, 1, Ordering::Relaxed, Ordering::Relaxed)
                .is_ok()
            {
                let gadget = self.gadget.lock().clone();
                let ok = gadget.is_some_and(|gadget| {
                    self.bus
                        .attach(self.port, gadget as Arc<dyn UsbDevice>)
                        .is_ok()
                });
                if !ok {
                    // Something else is in the socket: a machine description
                    // with a device plugged into a board acting as one.
                    self.attached.store(0, Ordering::Relaxed);
                }
            }
        } else if self
            .attached
            .compare_exchange(1, 0, Ordering::Relaxed, Ordering::Relaxed)
            .is_ok()
        {
            self.bus.detach(self.port);
        }
    }

    /// Whether a token can reach the device side at all.
    fn listening(&self, state: &State) -> bool {
        state.connected && state.device_mode() && self.clock_running()
    }

    /// A `SETUP` token and its `DATA0` packet (§12.7.3.8.1).
    fn token_setup(&self, endpoint: u8, packet: &SetupPacket) -> Status {
        let mut state = self.state.lock();
        if !self.listening(&state) || endpoint != 0 {
            return Status::NoDevice;
        }
        state.activity();
        // "The device controller MUST always accept a SETUP packet."
        state.ctl[..8].copy_from_slice(&packet.encode());
        // "These bits are cleared when a setup packet is received."
        state.ep_stall_arm = 0;
        state.sie_status |= ST_SETUP_REC;
        self.republish(&state);
        Status::Ack
    }

    /// The half of the buffer control word the controller is on, with which
    /// buffer that is. `commit` applies `SEL`.
    fn select(state: &mut State, bit: u32, cfg: &EpCfg, buf_ctrl: u32, commit: bool) -> bool {
        // "Reset buffer select to buffer 0."
        let sel = if buf_ctrl & BUF_SEL != 0 {
            0
        } else {
            state.buf_sel & bit
        };
        if commit {
            state.buf_sel = (state.buf_sel & !bit) | sel;
        }
        cfg.double && sel != 0
    }

    /// The transaction on buffer `which` ended: write the status back and
    /// raise what it raises (§12.7.3.8.2, "STATUS phase").
    #[allow(clippy::too_many_arguments)]
    fn complete(
        state: &mut State,
        n: usize,
        out: bool,
        cfg: &EpCfg,
        which: bool,
        half: u32,
        len: usize,
        flip: bool,
    ) {
        let bit = ep_bit(n, out);
        // "length, pid, and last_buff are set. Everything else is written to
        // zero" — and `FULL` says who holds the data now.
        let status =
            (half & (BUF_PID | BUF_LAST)) | (len as u32 & BUF_LEN) | if out { BUF_FULL } else { 0 };
        let off = BUF_CTRL_BASE + 8 * n + 4 * usize::from(out) + 2 * usize::from(which);
        state.set_ctl16(off, status as u16);
        if half & BUF_LAST != 0 {
            state.sie_status |= ST_TRANS_COMPLETE;
        }
        if cfg.double && flip {
            state.buf_sel ^= bit;
        }
        state.buffer_done(bit, which, cfg);
    }

    /// An `IN` token (§12.7.3.8.2). `commit` is false for the debug peek.
    fn token_in(&self, endpoint: u8, dst: &mut [u8], commit: bool) -> (Completion, Option<DataPid>) {
        let n = usize::from(endpoint & 0xf);
        let bit = ep_bit(n, false);
        let mut state = self.state.lock();
        if !self.listening(&state) {
            return (Completion::absent(), None);
        }
        if commit {
            state.activity();
            self.republish(&state);
        }
        let Some(cfg) = state.device_ep(n, false) else {
            return (Completion::absent(), None);
        };
        if state.ep_abort & bit != 0 {
            // "A NAK will be sent for every access to the endpoint until this
            // bit is cleared."
            return (Completion::nak(), None);
        }
        let buf_ctrl = state.ctl32(BUF_CTRL_BASE + 8 * n);
        if buf_ctrl & BUF_STALL != 0 && (n != 0 || state.ep_stall_arm & 1 != 0) {
            if commit && cfg.int_stall {
                state.stall_nak |= bit;
            }
            return (Completion::stall(), None);
        }
        let which = Registers::select(&mut state, bit, &cfg, buf_ctrl, commit);
        let half = if which { buf_ctrl >> 16 } else { buf_ctrl } & 0xffff;
        if half & (BUF_AVAIL | BUF_FULL) != (BUF_AVAIL | BUF_FULL) {
            if cfg.iso {
                // "If this is an isochronous endpoint, go to idle."
                return (Completion::absent(), None);
            }
            if commit && cfg.int_nak {
                state.stall_nak |= bit;
            }
            return (Completion::nak(), None);
        }
        let len = ((half & BUF_LEN) as usize).min(cfg.capacity());
        if len > dst.len() {
            // More staged than the host asked for in one packet.
            return (
                Completion {
                    status: Status::Babble,
                    len: 0,
                },
                None,
            );
        }
        self.ram_read(&state, cfg.buffer(which, buf_ctrl), &mut dst[..len]);
        // "isochronous data is always sent with a DATA0 pid."
        let pid = DataPid::from_toggle(!cfg.iso && half & BUF_PID != 0);
        if commit {
            if !cfg.iso {
                state.sie_status |= ST_ACK_REC;
            }
            Registers::complete(&mut state, n, false, &cfg, which, half, len, true);
        }
        (Completion::ack(len as u64), Some(pid))
    }

    /// An `OUT` token and its data packet (§12.7.3.8.3).
    fn token_out(&self, endpoint: u8, src: &[u8], pid: Option<DataPid>) -> Completion {
        let n = usize::from(endpoint & 0xf);
        let bit = ep_bit(n, true);
        let mut state = self.state.lock();
        if !self.listening(&state) {
            return Completion::absent();
        }
        state.activity();
        self.republish(&state);
        let Some(cfg) = state.device_ep(n, true) else {
            return Completion::absent();
        };
        if state.ep_abort & bit != 0 {
            return Completion::nak();
        }
        let buf_ctrl = state.ctl32(BUF_CTRL_BASE + 8 * n + 4);
        if buf_ctrl & BUF_STALL != 0 && (n != 0 || state.ep_stall_arm & 2 != 0) {
            if cfg.int_stall {
                state.stall_nak |= bit;
            }
            return Completion::stall();
        }
        let which = Registers::select(&mut state, bit, &cfg, buf_ctrl, true);
        let half = if which { buf_ctrl >> 16 } else { buf_ctrl } & 0xffff;
        if half & (BUF_AVAIL | BUF_FULL) != BUF_AVAIL {
            if cfg.iso {
                return Completion::absent();
            }
            if cfg.int_nak {
                state.stall_nak |= bit;
            }
            return Completion::nak();
        }
        if !cfg.iso && pid.is_some_and(|pid| pid.toggle() != (half & BUF_PID != 0)) {
            state.sie_status |= ST_DATA_SEQ_ERROR | ST_ENDPOINT_ERROR;
            // `EPn_SEQ` is the upper bit of the endpoint's pair.
            state.ep_rx_error |= 2 << (2 * n);
            return Completion::ack(src.len() as u64);
        }
        let len = src.len().min(cfg.capacity());
        let base = cfg.buffer(which, buf_ctrl);
        self.ram_write(&mut state, base, &src[..len]);
        let short = len < (half & BUF_LEN) as usize;
        if short {
            state.sie_status |= ST_RX_SHORT_PACKET;
        }
        let hold = short && n == 0 && state.sie_ctrl & SIE_EP0_STOP_ON_SHORT != 0;
        Registers::complete(&mut state, n, true, &cfg, which, half, len, !hold);
        Completion::ack(src.len() as u64)
    }

    /// The host reset the port.
    fn bus_reset(&self) {
        let mut state = self.state.lock();
        if !self.listening(&state) {
            return;
        }
        state.activity();
        state.sie_status |= ST_BUS_RESET;
        self.republish(&state);
    }

    /// A `SOF` went past.
    fn start_of_frame(&self, frame: u16) {
        let mut state = self.state.lock();
        if !self.listening(&state) {
            return;
        }
        state.activity();
        state.sof_rd = u32::from(frame & 0x7ff);
        state.sof_last = (state.tick & TIMESTAMP_MASK) as u32;
        state.latch |= INT_DEV_SOF;
        self.republish(&state);
    }

    /// The host drove resume signalling.
    fn resume(&self) {
        let mut state = self.state.lock();
        if !self.listening(&state) {
            return;
        }
        state.activity();
        self.republish(&state);
    }

    // -- the register file --------------------------------------------------

    fn read_register(&self, offset: u64, now: u64, attrs: MemAttrs) -> u32 {
        let pin = self.vbus_pin();
        let live = self.clock_running();
        let mut state = self.state.lock();
        match offset {
            ADDR_ENDP..=ADDR_ENDP15 => state.addr_endp[(offset / 4) as usize],
            MAIN_CTRL => state.main_ctrl,
            SOF_RD => {
                // "DEV_SOF: [...] Cleared by reading SOF_RD", and `HOST_SOF`
                // likewise; a debugger's read clears nothing.
                if !attrs.debug {
                    state.latch &= !(INT_DEV_SOF | INT_HOST_SOF);
                }
                state.sof_rd
            }
            SIE_CTRL => state.sie_ctrl,
            SIE_STATUS => {
                let mut v = state.sie_status;
                if state.connected && live {
                    v |= ST_CONNECTED | (LINE_J << ST_LINE_STATE_SHIFT);
                }
                if state.suspended {
                    v |= ST_SUSPENDED;
                }
                if state.vbus(pin) {
                    v |= ST_VBUS_DETECTED;
                }
                if state.pwr & PWR_OVERCURR_EN != 0 && state.pwr & PWR_OVERCURR != 0 {
                    v |= ST_VBUS_OVER_CURR;
                }
                v | state.host.status_bits()
            }
            INT_EP_CTRL => state.int_ep_ctrl,
            BUFF_STATUS => state.buff_status,
            BUFF_CPU_SHOULD_HANDLE => state.should_handle,
            EP_ABORT => state.ep_abort,
            EP_ABORT_DONE => state.ep_abort_done,
            EP_STALL_ARM => state.ep_stall_arm,
            NAK_POLL => state.nak_poll | state.host.retry_bits(),
            EP_STATUS_STALL_NAK => state.stall_nak,
            USB_MUXING => state.muxing,
            USB_PWR => state.pwr,
            USBPHY_DIRECT => state.phy_direct,
            USBPHY_DIRECT_OVERRIDE => state.phy_override,
            USBPHY_TRIM => state.phy_trim,
            LINESTATE_TUNING => state.linestate,
            INTR => state.intr(pin),
            INTE => state.inte,
            INTF => state.intf,
            INTS => state.ints(pin),
            // "Raw value of free-running PHY clock counter @48MHz."
            SOF_TIMESTAMP_RAW => (now & TIMESTAMP_MASK) as u32,
            SOF_TIMESTAMP_LAST => state.sof_last,
            SM_STATE => 0,
            EP_TX_ERROR => state.ep_tx_error,
            EP_RX_ERROR => state.ep_rx_error,
            DEV_SM_WATCHDOG => state.watchdog,
            _ => 0,
        }
    }

    fn write_register(&self, offset: u64, wdata: u32, op: AliasOp, now: u64) -> After {
        let mut after = After::default();
        let mut state = self.state.lock();
        // What the write would leave in an ordinary read/write register.
        let rw = |old: u32, mask: u32| op.apply(old, wdata) & mask;
        match offset {
            ADDR_ENDP => state.addr_endp[0] = rw(state.addr_endp[0], ADDR_ENDP_MASK),
            0x04..=ADDR_ENDP15 => {
                let n = (offset / 4) as usize;
                state.addr_endp[n] = rw(state.addr_endp[n], ADDR_ENDPN_MASK);
            }
            MAIN_CTRL => {
                state.main_ctrl = rw(state.main_ctrl, MAIN_CTRL_MASK);
                after.settle = true;
            }
            // "Set the SOF (Start of Frame) frame number in the host
            // controller."
            SOF_WR => state.host.set_frame(wdata),
            SIE_CTRL => {
                state.sie_ctrl = rw(state.sie_ctrl, SIE_CTRL_MASK & !SIE_STROBES);
                // A strobe is the written one itself; a write through the CLR
                // alias is not a request.
                let strobes = if op == AliasOp::Clear {
                    0
                } else {
                    wdata & SIE_STROBES
                };
                if strobes & SIE_RESUME != 0 && state.device_mode() && state.suspended {
                    after.wakeup = true;
                }
                after.host = host::strobe(&mut state, strobes, now);
                after.settle = true;
            }
            SIE_STATUS => {
                state.sie_status &= !(wdata & ST_LATCHED);
                // The three events cleared "by writing to" a read-only field.
                if wdata & ST_CONNECTED != 0 {
                    state.latch &= !INT_DEV_CONN_DIS;
                }
                if wdata & ST_SUSPENDED != 0 {
                    state.latch &= !INT_DEV_SUSPEND;
                }
                if wdata & ST_SPEED != 0 {
                    state.latch &= !INT_HOST_CONN_DIS;
                }
            }
            INT_EP_CTRL => state.int_ep_ctrl = rw(state.int_ep_ctrl, INT_EP_CTRL_MASK),
            BUFF_STATUS => state.clear_buff_status(wdata),
            EP_ABORT => {
                let old = state.ep_abort;
                state.ep_abort = rw(old, u32::MAX);
                // A transaction is atomic here, so the endpoint is idle and
                // the buffer control word is safe to change at once.
                state.ep_abort_done |= state.ep_abort & !old;
            }
            EP_ABORT_DONE => state.ep_abort_done &= !wdata,
            EP_STALL_ARM => state.ep_stall_arm = rw(state.ep_stall_arm, EP_STALL_ARM_MASK),
            NAK_POLL => {
                let cleared = state.nak_poll & NAK_EPX_STOPPED & !wdata;
                state.nak_poll = rw(state.nak_poll, NAK_POLL_RW) | cleared;
            }
            EP_STATUS_STALL_NAK => state.stall_nak &= !wdata,
            USB_MUXING => {
                state.muxing = rw(state.muxing, MUXING_MASK);
                after.settle = true;
            }
            USB_PWR => {
                state.pwr = rw(state.pwr, PWR_MASK);
                after.settle = true;
            }
            USBPHY_DIRECT => state.phy_direct = rw(state.phy_direct, PHY_DIRECT_RW),
            USBPHY_DIRECT_OVERRIDE => state.phy_override = rw(state.phy_override, PHY_OVERRIDE_MASK),
            USBPHY_TRIM => state.phy_trim = rw(state.phy_trim, PHY_TRIM_MASK),
            LINESTATE_TUNING => state.linestate = rw(state.linestate, LINESTATE_MASK),
            INTE => state.inte = rw(state.inte, INT_MASK),
            INTF => state.intf = rw(state.intf, INT_MASK),
            // "Write to each field to reset the counter to 0."
            EP_TX_ERROR => state.ep_tx_error &= !wdata,
            EP_RX_ERROR => state.ep_rx_error &= !wdata,
            DEV_SM_WATCHDOG => state.watchdog = rw(state.watchdog, WATCHDOG_RW),
            _ => {}
        }
        self.republish(&state);
        after
    }

    /// What a register write at `now` left to do, with no lock held.
    fn finish(&self, after: After, now: u64) {
        if after.settle {
            self.settle(Some(now));
        }
        if after.wakeup && self.attached.load(Ordering::Relaxed) != 0 {
            self.bus.signal_remote_wakeup(self.port);
        }
        if after.host {
            host::poke(self, Some(now));
            host::run(self);
        }
        self.refresh_irq();
    }

    /// Every register back to its reset value. Called with no lock held.
    fn reset_registers(&self, clear_ram: bool) {
        {
            let mut state = self.state.lock();
            // The cursor is this device's place in its domain, not chip
            // state, and the RAM is not the controller's to clear.
            let (tick, ctl) = (state.tick, state.ctl);
            *state = State::power_on();
            state.tick = tick;
            if clear_ram {
                // In range by construction.
                let _ = self.data.fill(0, DATA_BYTES, 0);
            } else {
                state.ctl = ctl;
            }
            self.republish(&state);
        }
        self.settle(None);
        self.refresh_irq();
    }
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        self.sync_event();
    }

    fn line_reset(&self) {
        self.reset_registers(false);
    }

    fn line_released(&self) {
        self.settle(None);
    }
}

impl RegBlock for Registers {
    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        self.sync(attrs);
        let value = self.read_register(offset, self.tick.load(Ordering::Relaxed), attrs);
        if offset == SOF_RD && !attrs.debug {
            self.refresh_irq();
        }
        self.lazy.settle(self.next_event_tick());
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write would start a transfer or clear an event.
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        let here = self.tick.load(Ordering::Relaxed);
        let now = self
            .lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0))
            .map_or(here, |writer| writer.max(here));
        let after = self.write_register(offset, wdata, op, now);
        self.finish(after, now);
        self.lazy.settle(self.next_event_tick());
        Ok(())
    }
}

/// The first 256 bytes of the RAM as the bus reaches them: the rest is a RAM
/// region laid over this aperture.
#[derive(Debug)]
struct ControlWords {
    regs: Arc<Registers>,
}

impl MemOps for ControlWords {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if offset.saturating_add(dst.len() as u64) > DPRAM_BYTES {
            return Err(BusError::BadAccess);
        }
        let state = self.regs.state.lock();
        self.regs.ram_read(&state, offset as usize, dst);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if offset.saturating_add(src.len() as u64) > DPRAM_BYTES {
            return Err(BusError::BadAccess);
        }
        let host = {
            let mut state = self.regs.state.lock();
            self.regs.ram_write(&mut state, offset as usize, src);
            // A buffer the host engine was waiting for may just have been
            // armed. A debugger's write is memory and nothing more.
            !attrs.debug && state.host.waiting()
        };
        if host {
            // The write itself is memory and happened where it happened;
            // what follows from it is placed where its writer stands.
            self.regs.sync(attrs);
            let now = self
                .regs
                .lazy
                .handle()
                .and_then(|handle| handle.writer_tick(attrs.requester.0));
            host::poke(&self.regs, now);
            self.regs.lazy.settle(self.regs.next_event_tick());
        }
        Ok(())
    }
}

/// The `vbus-detect` input, as something a wire can drive. Holds its device
/// weakly: the device owns the pin.
#[derive(Debug)]
struct VbusPin {
    owner: Weak<Registers>,
    inputs: FanIn,
}

impl WireSink for VbusPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        if let Some(owner) = self.owner.upgrade()
            && owner.vbus.swap(high, Ordering::Relaxed) != high
        {
            owner.sync_event();
            owner.settle(None);
            owner.refresh_irq();
        }
    }
}

/// This block seen from the bus. A separate object holding a [`Weak`] back
/// to the registers, so that plugging it into a [`UsbBus`] is not a
/// reference cycle.
struct Gadget {
    core: Weak<Registers>,
}

impl fmt::Debug for Gadget {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Gadget")
            .field("live", &(self.core.strong_count() > 0))
            .finish()
    }
}

impl Gadget {
    /// Run `f` on the block, caught up first and with its interrupt line
    /// brought up to date after.
    fn with<T>(&self, absent: T, f: impl FnOnce(&Registers) -> T) -> T {
        let Some(core) = self.core.upgrade() else {
            return absent;
        };
        core.sync_event();
        let out = f(&core);
        core.refresh_irq();
        out
    }
}

impl UsbDevice for Gadget {
    fn speed(&self) -> Speed {
        // "a Full Speed (FS) device (12 Mb/s)", and nothing else.
        Speed::Full
    }

    fn address(&self) -> DeviceAddress {
        match self.core.upgrade() {
            Some(core) => DeviceAddress((core.state.lock().addr_endp[0] & ADDR_ADDRESS) as u8),
            None => DeviceAddress::DEFAULT,
        }
    }

    fn bus_reset(&self) {
        self.with((), Registers::bus_reset);
    }

    fn start_of_frame(&self, frame: u16) {
        self.with((), |core| core.start_of_frame(frame));
    }

    fn resume(&self) {
        self.with((), Registers::resume);
    }

    fn setup(&self, endpoint: u8, packet: SetupPacket) -> Status {
        self.with(Status::NoDevice, |core| core.token_setup(endpoint, &packet))
    }

    fn transfer_in(&self, endpoint: u8, dst: &mut [u8]) -> Completion {
        self.transfer_in_pid(endpoint, dst).0
    }

    fn transfer_in_pid(&self, endpoint: u8, dst: &mut [u8]) -> (Completion, Option<DataPid>) {
        self.with((Completion::absent(), None), |core| {
            core.token_in(endpoint, dst, true)
        })
    }

    fn transfer_out(&self, endpoint: u8, src: &[u8]) -> Completion {
        self.with(Completion::absent(), |core| {
            core.token_out(endpoint, src, None)
        })
    }

    fn transfer_out_pid(&self, endpoint: u8, src: &[u8], pid: DataPid) -> Completion {
        self.with(Completion::absent(), |core| {
            core.token_out(endpoint, src, Some(pid))
        })
    }

    fn peek_in(&self, endpoint: u8, dst: &mut [u8]) -> Completion {
        match self.core.upgrade() {
            Some(core) => core.token_in(endpoint, dst, false).0,
            None => Completion::absent(),
        }
    }
}

/// The RP2350 USB controller.
#[derive(Debug)]
pub struct Usb {
    regs: Arc<Registers>,
    region: RegionRef,
    dpram: RegionRef,
    /// The `clocks` property: the `rp.clocks` object to ask about `clk_usb`.
    clocks: Option<String>,
}

impl Usb {
    /// Validate `props` and build the device.
    ///
    /// Properties:
    ///
    /// * `bus` — the named [`UsbBus`] whose port is this board's USB socket.
    ///   Required.
    /// * `port` — which port of it. Defaults to 0.
    /// * `clocks` — the `rp.clocks` object, so that the block stops when
    ///   `clk_usb` does. Without it the clock always runs.
    /// * `clock` — the machine's: the `clk_usb` domain.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or missing property.
    pub fn new(props: &Props) -> Result<Usb> {
        let mut r = props.reader();
        let bus_name = String::from(r.require_str("bus")?);
        let port = r.or_range("port", 0u64, 0..=14)? as u8;
        let clocks = r.optional_str("clocks")?.map(String::from);
        r.touch("clock");
        r.finish()?;
        let bus = buses::attach(props, &bus_name, port.saturating_add(1))?;
        Usb::build(bus, port, clocks)
    }

    /// The controller on port `port` of a bus the caller holds.
    ///
    /// # Errors
    ///
    /// If the RAM cannot be allocated.
    pub fn with_bus(bus: Arc<UsbBus>, port: u8) -> Result<Usb> {
        Usb::build(bus, port, None)
    }

    fn build(bus: Arc<UsbBus>, port: u8, clocks: Option<String>) -> Result<Usb> {
        let data = Arc::new(RamStore::try_new(DATA_BYTES)?);
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on()),
            data: Arc::clone(&data),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            reset: ResetInput::new(),
            vbus: AtomicBool::new(false),
            vbus_pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            rates: Mutex::with_rank(LockRank::LEAF, None),
            bus,
            port,
            attached: AtomicU32::new(0),
            gadget: Mutex::with_rank(LockRank::WIRE, None),
        });
        *regs.gadget.lock() = Some(Arc::new(Gadget {
            core: Arc::downgrade(&regs),
        }));
        let region = Arc::new(Region::io(
            "usb",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        let aperture = Region::io(
            "usb.dpram.ctl",
            DPRAM_BYTES,
            Arc::new(ControlWords {
                regs: Arc::clone(&regs),
            }),
        );
        // The packet buffers are plain RAM over the aperture: only the
        // control words are calls.
        let dpram = Arc::new(Region::container(
            "usb.dpram",
            DPRAM_BYTES,
            vec![
                Mapping::new(Arc::new(aperture), 0),
                Mapping::new(
                    Arc::new(Region::ram("usb.dpram.data", data)),
                    CTL_BYTES as u64,
                )
                .with_priority(1),
            ],
        ));
        Ok(Usb {
            regs,
            region,
            dpram,
            clocks,
        })
    }

    /// The bus this controller's socket is a port of.
    #[must_use]
    pub fn bus(&self) -> &Arc<UsbBus> {
        &self.regs.bus
    }

    /// Whether the device half is plugged into the bus: its pull-up is on.
    #[must_use]
    pub fn is_attached(&self) -> bool {
        self.regs.attached.load(Ordering::Relaxed) != 0
    }

    /// Give the block the clock tree to ask whether `clk_usb` is running —
    /// what `clocks = "…"` does in a machine file.
    pub fn connect_clocks(&self, rates: Arc<Rates>) {
        *self.regs.rates.lock() = Some(rates);
    }
}

impl Device for Usb {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.regs.settle(None);
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        self.regs.reset_registers(kind.is_power_on());
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let mut data = vec![0u8; DATA_BYTES as usize];
        self.regs
            .data
            .read_at(0, &mut data)
            .map_err(|_| Error::State("the USB RAM is unreadable".into()))?;
        let state = self.regs.state.lock();
        for word in state.addr_endp {
            w.write_u32(word)?;
        }
        for word in [
            state.main_ctrl,
            state.sof_rd,
            state.sie_ctrl,
            state.sie_status,
            state.int_ep_ctrl,
            state.buff_status,
            state.should_handle,
            state.second_done,
            state.ep_abort,
            state.ep_abort_done,
            state.ep_stall_arm,
            state.nak_poll,
            state.stall_nak,
            state.muxing,
            state.pwr,
            state.phy_direct,
            state.phy_override,
            state.phy_trim,
            state.linestate,
            state.inte,
            state.intf,
            state.latch,
            state.sof_last,
            state.ep_tx_error,
            state.ep_rx_error,
            state.watchdog,
            state.buf_sel,
        ] {
            w.write_u32(word)?;
        }
        w.write_bool(state.connected)?;
        w.write_bool(state.suspended)?;
        w.write_u64(state.suspend_at)?;
        state.host.save(w)?;
        w.write_bytes(&state.ctl)?;
        w.write_bytes(&data)?;
        w.write_u64(state.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        let mut state = State::power_on();
        for word in &mut state.addr_endp {
            *word = r.read_u32()? & ADDR_ENDPN_MASK;
        }
        state.addr_endp[0] &= ADDR_ENDP_MASK;
        state.main_ctrl = r.read_u32()? & MAIN_CTRL_MASK;
        state.sof_rd = r.read_u32()? & 0x7ff;
        state.sie_ctrl = r.read_u32()? & SIE_CTRL_MASK & !SIE_STROBES;
        state.sie_status = r.read_u32()? & ST_LATCHED;
        state.int_ep_ctrl = r.read_u32()? & INT_EP_CTRL_MASK;
        state.buff_status = r.read_u32()?;
        state.should_handle = r.read_u32()?;
        state.second_done = r.read_u32()?;
        state.ep_abort = r.read_u32()?;
        state.ep_abort_done = r.read_u32()?;
        state.ep_stall_arm = r.read_u32()? & EP_STALL_ARM_MASK;
        state.nak_poll = r.read_u32()? & (NAK_POLL_RW | NAK_EPX_STOPPED);
        state.stall_nak = r.read_u32()?;
        state.muxing = r.read_u32()? & MUXING_MASK;
        state.pwr = r.read_u32()? & PWR_MASK;
        state.phy_direct = r.read_u32()? & PHY_DIRECT_RW;
        state.phy_override = r.read_u32()? & PHY_OVERRIDE_MASK;
        state.phy_trim = r.read_u32()? & PHY_TRIM_MASK;
        state.linestate = r.read_u32()? & LINESTATE_MASK;
        state.inte = r.read_u32()? & INT_MASK;
        state.intf = r.read_u32()? & INT_MASK;
        state.latch = r.read_u32()? & INT_MASK;
        state.sof_last = r.read_u32()? & TIMESTAMP_MASK as u32;
        state.ep_tx_error = r.read_u32()?;
        state.ep_rx_error = r.read_u32()?;
        state.watchdog = r.read_u32()? & WATCHDOG_RW;
        state.buf_sel = r.read_u32()?;
        state.connected = r.read_bool()?;
        state.suspended = r.read_bool()?;
        state.suspend_at = r.read_u64()?;
        state.host = host::HostState::load(r)?;
        let ctl = r.read_bytes()?;
        if ctl.len() != CTL_BYTES {
            return Err(Error::State(format!(
                "snapshot has {} bytes of USB control words, this block has {CTL_BYTES}",
                ctl.len()
            )));
        }
        state.ctl.copy_from_slice(ctl);
        let data = r.read_bytes()?;
        if data.len() as u64 != DATA_BYTES {
            return Err(Error::State(format!(
                "snapshot has {} bytes of USB buffer RAM, this block has {DATA_BYTES}",
                data.len()
            )));
        }
        self.regs
            .data
            .write_at(0, data)
            .map_err(|_| Error::State("the USB RAM is unwritable".into()))?;
        state.tick = r.read_u64()?;
        if state.next_event() <= state.tick {
            return Err(Error::State(format!(
                "snapshot has a USB event at tick {} on a block already at {}",
                state.next_event(),
                state.tick
            )));
        }
        let connected = state.connected;
        {
            let mut held = self.regs.state.lock();
            *held = state;
            self.regs.republish(&held);
        }
        // The socket follows the restored state; nothing about the state
        // follows from plugging it.
        self.regs.plug(connected);
        host::after_load(&self.regs);
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.region)),
            "dpram" => Some(Arc::clone(&self.dpram)),
            _ => None,
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = resetin::sink(&self.regs, port, sources) {
            return Some(pin);
        }
        if port != VBUS_PIN {
            return None;
        }
        let pin = Arc::new(VbusPin {
            owner: Arc::downgrade(&self.regs),
            inputs: FanIn::new(sources),
        });
        self.regs.vbus_pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("a USB controller drives `{IRQ_PIN}` and nothing else"),
            });
        }
        *self.regs.irq.lock() = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.regs.refresh_irq();
        }
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that a write is placed where its writer stands.
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Usb {
    fn bind(&self, ctx: &crate::machine::BindCtx<'_>) -> Result<()> {
        if let Some(name) = &self.clocks {
            self.connect_clocks(ctx.export_as::<Rates>(name, ExportId::CLOCK_TREE)?);
        }
        Ok(())
    }
}

/// The `rp.usb` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 USB controller: a full-speed device on a USB bus or the host of one, with \
              its dual-port RAM, double buffering, suspend and every interrupt source",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the USB bus whose port is this controller's socket",
        },
        PropertySpec {
            name: "port",
            kind: ValueKind::Uint,
            required: false,
            summary: "which port of the bus (default 0)",
        },
        PropertySpec {
            name: "clocks",
            kind: ValueKind::Str,
            required: false,
            summary: "the rp.clocks object; with it the block stops when clk_usb does",
        },
    ],
    construct: |props| Ok(Box::new(Usb::new(props)?)),
};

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Usb::new(props)?)))
}

/// What the validator should know about `rp.usb`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("bus", ValueKind::Str).required())
            .prop(PropSchema::new("port", ValueKind::Uint).range(0, 14))
            .prop(PropSchema::new("clocks", ValueKind::Str))
            .region("")
            .region("regs")
            .region("dpram")
            .port(IRQ_PIN, PortDir::Out)
            .port(VBUS_PIN, PortDir::In)
            .port(resetin::RESET_PIN, PortDir::In),
    ]
}

#[cfg(test)]
mod host_tests;
#[cfg(test)]
mod tests;
